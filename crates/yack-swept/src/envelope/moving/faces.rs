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

/// How far an edge's piece `pg` lies from `map`'s curve at `tau`: the greatest, over five places along it, of the distance from the piece's
/// point to the curve's own point at that point's coordinate; `None` where the curve has no point there.
fn seam_distance(ctx: &Ctx, map: &CharMap, f: usize, tau: f64, pg: &yack_boolean::pieces::PieceGeom) -> Option<f64> {
    let face = ctx.faces.get(f)?;
    let curve = pg.curve.as_ref()?;
    let mut worst = 0.0f64;
    for t in [0.1, 0.3, 0.5, 0.7, 0.9] {
        let p = curve.eval(pg.range.0 + (pg.range.1 - pg.range.0) * t);
        let x = map.coord(tau, face.surface.project(p))?;
        worst = worst.max(map.point(tau, x)?.dist(p));
    }
    Some(worst)
}

/// The link a piece of the cut of the body at `tau` (`cut`, its vertices and pieces shifted by `shift` and `pshift` in the result) makes in
/// `plane`, where it lies on `map`'s curve: for a cut curve of the face, where the curve's branch holds it; for an edge's piece
/// (`edge`), where it lies on the curve all along. Whether it made one.
fn cut_link(
    ctx: &Ctx,
    map: &CharMap,
    f: usize,
    plane: &mut Plane,
    at: (f64, &crate::envelope::cut::Cut, usize, usize),
    pid: usize,
    edge: bool,
) -> Result<bool> {
    let (tau, cut, shift, pshift) = at;
    let face = ctx.faces.get(f).ok_or_else(|| missing("face"))?;
    let pg = cut.pieces.get(pid).ok_or_else(|| missing("piece"))?;
    let Some(curve) = pg.curve.as_ref() else {
        return if edge { Ok(false) } else { Err(Error::Numerical("a grazing curve with no curve".into())) };
    };
    let near = |t: f64| curve.eval(pg.range.0 + (pg.range.1 - pg.range.0) * t);
    if edge {
        // On the curve at the places along it: the curve's own point at the piece's coordinate there is the piece's point.
        if !seam_distance(ctx, map, f, tau, pg).is_some_and(|d| d <= 1e-7 * ctx.size.max(1.0)) { // tol: relative, one place
            return Ok(false);
        }
    } else if !map.holds(tau, face.surface.project(near(0.5))) {
        return Ok(false);
    }
    // Each end read on the side of a seam its piece reaches it from.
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
    Ok(true)
}

/// The plane of (tau, place along the curve) of face `f`'s grazing curve `map`, its range, and whether it has any link.
fn build_plane(ctx: &Ctx, map: &CharMap, f: usize, poles: &[(f64, usize, usize)]) -> Result<(Plane, (f64, f64), bool)> {
    let (n0, np0) = (ctx.cut0.pool.len(), ctx.cut0.pieces.len());
    let range = map.range();
    let mut plane = Plane::new(Vec2::new(ctx.span.1 - ctx.span.0, range.1 - range.0));
    let mut any = false;
    for (tau, first) in [(ctx.span.0, true), (ctx.span.1, false)] {
        let (cut, shift, pshift) = if first { (&ctx.cut0, 0, 0) } else { (&ctx.cut1, n0, np0) };
        let curves: &[usize] = cut.curves.get(f).map_or(&[][..], Vec::as_slice);
        for &pid in curves {
            if cut_link(ctx, map, f, &mut plane, (tau, cut, shift, pshift), pid, false)? {
                any = true;
            }
        }
        // A grazing curve that lies along an edge of the face where the span starts or ends (a sphere's meridian on its seam) is that
        // edge's own piece, not a cut of the face: it closes the sheet's region all the same.
        for edge in ctx.edges.iter().filter(|e| e.sides.iter().any(|s| s.1 == f)) {
            for &pid in cut.edges.get(&edge.id).map_or(&[][..], Vec::as_slice) {
                if !curves.contains(&pid) && cut_link(ctx, map, f, &mut plane, (tau, cut, shift, pshift), pid, true)? {
                    any = true;
                }
            }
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
    Ok((plane, range, any))
}

/// The faces the grazing curve of face `f` sweeps.
fn branch(ctx: &Ctx, map: &CharMap, f: usize, feature: &str, poles: &[(f64, usize, usize)]) -> Result<Vec<Side>> {
    let face = ctx.faces.get(f).ok_or_else(|| missing("face"))?;
    let (plane, range, any) = build_plane(ctx, map, f, poles)?;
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
        // On the face: inside its domain, or on the seam of a periodic surface (a sphere's meridian at its start, where the curve lies on the
        // seam edge: the domain calls the seam a boundary, but the face is there).
        let on_seam = || {
            face.surface.u_period().is_some_and(|per| {
                let u = uv.x.rem_euclid(per);
                u <= 1e-6 * per || per - u <= 1e-6 * per // tol: relative, on the seam
            })
        };
        let there = match face.dom.locate(p) {
            Where::Inside(_) => true,
            Where::Boundary => on_seam(),
            Where::Outside => false,
        };
        if !there {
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

/// What the grazing curves of the sphere faces make (test probe): per curve, the links, the regions, and for each region its inside point,
/// the curve's point there and where the face locates it; and for each end the seam distances.
#[cfg(test)]
pub(crate) fn probe(ctx: &mut Ctx) -> Result<Vec<String>> {
    let mut out = Vec::new();
    for f in 0..ctx.faces.len() {
        if !ctx.faces.get(f).is_some_and(|x| matches!(x.surface, yack_geom::Surface::Sphere(_))) {
            continue;
        }
        let poles = pole_paths(ctx, f)?;
        out.push(format!("poles {poles:?}"));
        for map in CharMap::of(ctx, f)? {
            let (plane, range, any) = build_plane(ctx, &map, f, &poles)?;
            let reach = 1e-3 * (ctx.span.1 - ctx.span.0).min(range.1 - range.0);
            let regions = plane.regions(reach)?;
            let mut line = format!("map across {} any {any} nodes {} links {} regions {}", map.is_across(), plane.nodes.len(), plane.links.len(), regions.len());
            for region in &regions {
                let at = plane.inside(region, reach);
                let uv = at.and_then(|a| map.uv(a.x, a.y));
                let place = uv.map(|q| ctx.faces.get(f).map(|x| format!("{:?}", x.dom.locate(x.surface.eval(q.x, q.y)))).unwrap_or_default());
                line.push_str(&format!(" | at {at:?} uv {uv:?} {place:?}"));
            }
            out.push(line);
            for (tau, first) in [(ctx.span.0, true), (ctx.span.1, false)] {
                let cut = if first { &ctx.cut0 } else { &ctx.cut1 };
                for edge in ctx.edges.iter().filter(|e| e.sides.iter().any(|s| s.1 == f)) {
                    for &pid in cut.edges.get(&edge.id).map_or(&[][..], Vec::as_slice) {
                        let d = cut.pieces.get(pid).and_then(|pg| seam_distance(ctx, &map, f, tau, pg));
                        out.push(format!("  seam piece {pid} at tau {tau}: distance {d:?}"));
                    }
                }
            }
        }
    }
    Ok(out)
}
