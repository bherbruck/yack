// yack: the faces' planes of (tau, place along a grazing curve): each region where the curve lies on its face is swept into a face (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/moving/faces.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; every read checked (no indexing, no expect); `// tol:` marks.
//! The faces' planes of (τ, place along a grazing curve): each region where the curve lies on its
//! face is swept into a face of the result. Its sides are the curves where the face grazes the
//! motion along its edges, carried over from the edges' planes, and the face's grazing curves where
//! the span starts and ends.

use yack_base::kernel::{Error, Result};
use yack_math::kernel::{Point3, Vec2};
use yack_topo::domain::Where;

use super::charmap::CharMap;
use super::region::{self, Along, Plane};
use super::{Ctx, Side};

fn missing(what: &str) -> Error {
    Error::Numerical(format!("a sweep's face names a {what} that is not there"))
}

/// The faces the grazing curves sweep where they lie on their faces.
pub(crate) fn faces(ctx: &mut Ctx, feature: &str) -> Result<()> {
    let mut made = Vec::new();
    for f in 0..ctx.faces.len() {
        if ctx.faces.get(f).is_none_or(|face| face.still) {
            continue;
        }
        let poles = pole_paths(ctx, f)?;
        for map in CharMap::of(ctx, f)? {
            made.extend(branch(ctx, &map, f, feature, &poles)?);
        }
    }
    ctx.sides.extend(made);
    Ok(())
}

/// A sphere's poles, each a vertex with no edge curve: its `v` on the face, its body vertex, and the piece of its path over the span. The
/// meridians a sphere grazes along end at them, so the sheets they sweep are bounded along these paths.
fn pole_paths(ctx: &mut Ctx, f: usize) -> Result<Vec<(f64, usize, usize)>> {
    let Some(face) = ctx.faces.get(f) else { return Ok(Vec::new()) };
    if !matches!(face.surface, yack_geom::Surface::Sphere(_)) {
        return Ok(Vec::new());
    }
    let id = face.id;
    let mut found: Vec<(f64, usize)> = Vec::new();
    for &lp in &ctx.body.face(id).loops {
        for &c in &ctx.body.lp(lp).coedges {
            let edge = ctx.body.edge(ctx.body.coedge(c).edge);
            if edge.curve.is_some() {
                continue;
            }
            let v = edge.start.index();
            let Some(&p) = ctx.cut0.pool.get(v) else { continue };
            let at = ctx.faces.get(f).map_or(0.0, |x| x.surface.project(p).y);
            if !found.iter().any(|&(_, w)| w == v) {
                found.push((at, v));
            }
        }
    }
    let n0 = ctx.cut0.pool.len();
    let span = ctx.span;
    let mut out = Vec::new();
    for (v_on_face, v) in found {
        let pid = ctx.path(v, (span.0, v), (span.1, v + n0))?;
        out.push((v_on_face, v, pid));
    }
    Ok(out)
}

/// The coordinate along `map` of the body point `p`, a point of the face, at `tau`, taken on the
/// side of a seam nearest `hint`.
fn coord_of(ctx: &Ctx, map: &CharMap, f: usize, tau: f64, p: Point3, hint: Option<f64>) -> Option<f64> {
    let s = &ctx.faces.get(f)?.surface;
    let mut uv = s.project(p);
    if let (Some(h), Some(per)) = (hint, s.u_period()) {
        uv.x += ((h - uv.x) / per).round() * per;
    }
    map.coord(tau, uv)
}

/// The faces the grazing curve of face `f` sweeps.
fn branch(ctx: &Ctx, map: &CharMap, f: usize, feature: &str, poles: &[(f64, usize, usize)]) -> Result<Vec<Side>> {
    let face = ctx.faces.get(f).ok_or_else(|| missing("face"))?;
    let (n0, np0) = (ctx.cut0.pool.len(), ctx.cut0.pieces.len());
    let range = map.range();
    let mut plane = Plane::new(Vec2::new(ctx.span.1 - ctx.span.0, range.1 - range.0));
    let mut any = false;
    for (tau, first) in [(ctx.span.0, true), (ctx.span.1, false)] {
        let (cut, shift, pshift) = if first { (&ctx.cut0, 0, 0) } else { (&ctx.cut1, n0, np0) };
        for &pid in cut.curves.get(f).map_or(&[][..], Vec::as_slice) {
            let pg = cut.pieces.get(pid).ok_or_else(|| missing("piece"))?;
            let curve = pg.curve.as_ref().ok_or_else(|| Error::Numerical("a grazing curve with no curve".into()))?;
            let mid = curve.eval(0.5 * (pg.range.0 + pg.range.1));
            if !map.holds(tau, face.surface.project(mid)) {
                continue;
            }
            // Each end read on the side of a seam its piece reaches it from.
            let near = |t: f64| curve.eval(pg.range.0 + (pg.range.1 - pg.range.0) * t);
            let hint_a = coord_of(ctx, map, f, tau, near(0.05), None); // tol: a share of the piece, near its start
            let hint_b = coord_of(ctx, map, f, tau, near(0.95), None);
            let (Some(&pa), Some(&pb)) = (cut.pool.get(pg.v0), cut.pool.get(pg.v1)) else {
                return Err(missing("vertex"));
            };
            let (Some(xa), Some(xb)) = (coord_of(ctx, map, f, tau, pa, hint_a), coord_of(ctx, map, f, tau, pb, hint_b)) else {
                return Err(Error::Numerical("a face's grazing curve where the span starts or ends has no place".into()));
            };
            let a = plane.node(Vec2::new(tau, xa), Some(pg.v0 + shift));
            let b = plane.node(Vec2::new(tau, xb), Some(pg.v1 + shift));
            plane.link(a, b, vec![Vec2::new(tau, xa), Vec2::new(tau, xb)], Along::Piece(pid + pshift, true));
            any = true;
        }
    }
    // Where a curve runs by `v` it ends at the poles: the sheet is bounded there by each pole's path.
    if map.is_across() && any {
        let n0 = ctx.cut0.pool.len();
        for &(at, v, pid) in poles {
            let x = if (at - range.0).abs() <= (at - range.1).abs() { range.0 } else { range.1 };
            let a = plane.node(Vec2::new(ctx.span.0, x), Some(v));
            let b = plane.node(Vec2::new(ctx.span.1, x), Some(v + n0));
            let line = Along::Line { piece: pid, origin: Vec2::new(0.0, x), dir: Vec2::new(1.0, 0.0) };
            plane.link(a, b, vec![Vec2::new(ctx.span.0, x), Vec2::new(ctx.span.1, x)], line);
        }
    }
    let mut seen: Vec<(usize, Vec2)> = Vec::new();
    for gz in ctx.grazes.iter().filter(|g| g.face == f) {
        let edge = ctx.edges.get(gz.edge).ok_or_else(|| missing("edge"))?;
        for &(c, side_face) in &edge.sides {
            if side_face != f {
                continue;
            }
            let uvs = ctx.body.coedge_uvs(c, &gz.pts.iter().map(|q| q.y).collect::<Vec<f64>>());
            let k = gz.pts.len() / 2;
            let (Some(q), Some(&uv)) = (gz.pts.get(k), uvs.get(k)) else { continue };
            if !map.holds(q.x, uv) {
                continue;
            }
            let pts = gz
                .pts
                .iter()
                .zip(&uvs)
                .map(|(q, &uv)| map.coord(q.x, uv).map(|x| Vec2::new(q.x, x)))
                .collect::<Option<Vec<Vec2>>>()
                .ok_or_else(|| Error::Numerical("a grazing curve runs off its face".into()))?;
            // A seam whose two sides differ only in the parameter the plane does not hold (a
            // torus's seam along `u`) is one link.
            let (Some(&first), Some(&last)) = (pts.first(), pts.last()) else { continue };
            if seen.iter().any(|s: &(usize, Vec2)| s.0 == gz.piece && s.1.dist(first) <= 0.0) {
                continue;
            }
            seen.push((gz.piece, first));
            let a = plane.node(first, Some(gz.ends.0));
            let b = plane.node(last, Some(gz.ends.1));
            plane.link(a, b, pts, Along::Piece(gz.piece, true));
            any = true;
        }
    }
    if !any {
        return Ok(Vec::new());
    }
    let reach = 1e-3 * (ctx.span.1 - ctx.span.0).min(range.1 - range.0); // tol: relative, the graph's reach
    let regions = plane.regions(reach)?;
    let place = |q: Vec2| -> Point3 {
        let p = map.point(q.x, q.y).unwrap_or(Point3::ZERO);
        ctx.pose(q.x).point(p)
    };
    // The surface need follow the map only where the curve's point is on or near the face: beside
    // it the point may run off far, as where a cylinder's curve leaves past its end.
    let (dlo, dhi) = (face.dom.lo, face.dom.hi);
    let margin = (dhi - dlo) * 0.1; // tol: a tenth of the face, beside it
    let periods = (face.surface.u_period(), face.surface.v_period());
    let within = |x: f64, lo: f64, hi: f64, m: f64, period: Option<f64>| match period {
        Some(p) => lo - m + (x - (lo - m)).rem_euclid(p) <= hi + m,
        None => x >= lo - m && x <= hi + m,
    };
    let care = |q: Vec2| {
        map.uv(q.x, q.y).is_some_and(|uv| {
            within(uv.x, dlo.x, dhi.x, margin.x, periods.0) && within(uv.y, dlo.y, dhi.y, margin.y, periods.1)
        })
    };
    // One surface for the whole plane where the curve's map holds over all of it; else one for
    // each region.
    let mut sheet: Option<Option<region::Sheet>> = None;
    let mut made = Vec::new();
    for region in &regions {
        let at = plane.inside(region, reach).ok_or_else(|| Error::Numerical("a region of a face's sweep has no inside".into()))?;
        let Some(uv) = map.uv(at.x, at.y) else {
            continue;
        };
        let p = face.surface.eval(uv.x, uv.y);
        if !matches!(face.dom.locate(p), Where::Inside(_)) {
            continue;
        }
        // The face reaches back from the grazing curve against the velocity. Where that is the
        // side the face moves outward on, it folds back over that side and faces the other way:
        // on the outer side of a turn the curve bounds what that side sweeps from within.
        let side = if map.rise(at.x, uv) >= 0.0 { 1.0 } else { -1.0 };
        let outward = ctx.pose(at.x).vector(map.normal(uv) * side);
        if sheet.is_none() {
            sheet = Some(region::sheet(ctx, &plane, &place, &care).ok());
        }
        let own;
        let sh = match &sheet {
            Some(Some(s)) => s,
            _ => {
                own = region::sheet_of(ctx, &plane, region, &place, &care)?;
                &own
            }
        };
        let (out, folds) = region::face(ctx, &plane, region, sh, at, outward, feature)?;
        made.push(Side { face: out, owner: f, whole: true, folds });
    }
    Ok(made)
}
