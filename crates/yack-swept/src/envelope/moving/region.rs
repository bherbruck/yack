// yack: a parameter plane of the sweep as a graph, each region of it made a face of the result (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/moving/region.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths (`UvMap::Fitted` of a `NurbsCurve` for upstream's spline pcurve); BTreeMap for HashMap; every
//   read checked (no indexing, no expect); `// tol:` marks; tests are new, on a square plane with a link across it.
//! A parameter plane of the sweep as a graph, and each of its regions made a face of the result:
//! the surface fitted to where the plane's points are carried, its loops trims along the pieces the
//! region's links stand for, and its side the one the body's outward normal there faces.

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use yack_base::kernel::{Error, Result};
use yack_boolean::pieces::OutFace;
use yack_geom::Surface;
use yack_math::kernel::{Point3, Vec2, Vec3};
use yack_topo::FaceName;
use yack_topo::domain::{Trim, UvMap};

use super::graph::{self, Link, Region};
use super::{Ctx, fit};
use crate::envelope::trim::pfit::fit_spline;

/// What a link stands for: a piece of the result, run along its parameter from the link's first
/// node or against it; or a piece run along its parameter `p` from the first node, whose point in
/// the plane is `origin + p·dir`.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Along {
    Piece(usize, bool),
    Line { piece: usize, origin: Vec2, dir: Vec2 },
}

/// A graph in a plane of parameters: nodes, each a vertex of the result or a corner of the plane,
/// and links between them. `scale` is the plane's extent each way.
pub(crate) struct Plane {
    pub nodes: Vec<Vec2>,
    pub ids: Vec<Option<usize>>,
    pub links: Vec<Link>,
    pub along: Vec<Along>,
    scale: Vec2,
    by_id: BTreeMap<usize, Vec<usize>>,
}

impl Plane {
    pub(crate) fn scale(&self) -> Vec2 {
        self.scale
    }

    pub(crate) fn new(scale: Vec2) -> Plane {
        Plane { nodes: Vec::new(), ids: Vec::new(), links: Vec::new(), along: Vec::new(), scale, by_id: BTreeMap::new() }
    }

    /// The node at `p` for vertex `id` of the result: one for each place in the plane the vertex
    /// is at (a vertex on a seam is at two).
    pub(crate) fn node(&mut self, p: Vec2, id: Option<usize>) -> usize {
        let near = |q: Vec2| (q.x - p.x).abs() / self.scale.x + (q.y - p.y).abs() / self.scale.y <= 1e-6; // tol: relative to the plane, one node
        if let Some(i) = id
            && let Some(&k) = self.by_id.get(&i).and_then(|l| l.iter().find(|&&k| self.nodes.get(k).is_some_and(|&n| near(n))))
        {
            return k;
        }
        self.nodes.push(p);
        self.ids.push(id);
        let k = self.nodes.len() - 1;
        if let Some(i) = id {
            self.by_id.entry(i).or_default().push(k);
        }
        k
    }

    pub(crate) fn link(&mut self, a: usize, b: usize, pts: Vec<Vec2>, along: Along) {
        if a == b && pts.len() <= 2 {
            return;
        }
        self.links.push(Link { a, b, pts });
        self.along.push(along);
    }

    pub(crate) fn regions(&self, reach: f64) -> Result<Vec<Region>> {
        graph::regions(&self.nodes, &self.links, reach)
    }

    pub(crate) fn inside(&self, region: &Region, reach: f64) -> Option<Vec2> {
        graph::inside(&self.links, region, reach)
    }

    /// The points of link `k`.
    fn points(&self, k: usize) -> &[Vec2] {
        self.links.get(k).map_or(&[][..], |l| l.pts.as_slice())
    }
}

/// Where a plane's points are carried, and the surface through them.
pub(crate) struct Sheet<'a> {
    pub surface: Surface,
    pub map: &'a dyn Fn(Vec2) -> Point3,
}

/// The surface through `map` over the links of `plane` that stand for pieces, one for every face of
/// the plane so the faces of one curve's sweep lie on one surface.
/// `care` says where in the plane the surface must follow the map: off it, the map may run away.
pub(crate) fn sheet<'a>(
    ctx: &Ctx,
    plane: &Plane,
    map: &'a dyn Fn(Vec2) -> Point3,
    care: &dyn Fn(Vec2) -> bool,
) -> Result<Sheet<'a>> {
    let all: Vec<usize> = (0..plane.links.len()).collect();
    sheet_over(ctx, plane, &all, map, care)
}

/// The surface through `map` over `region` of `plane` alone, where the map runs off over the
/// rest of the plane.
pub(crate) fn sheet_of<'a>(
    ctx: &Ctx,
    plane: &Plane,
    region: &Region,
    map: &'a dyn Fn(Vec2) -> Point3,
    care: &dyn Fn(Vec2) -> bool,
) -> Result<Sheet<'a>> {
    let links: Vec<usize> = region.loops.iter().flatten().map(|x| x.0).collect();
    sheet_over(ctx, plane, &links, map, care)
}

fn sheet_over<'a>(
    ctx: &Ctx,
    plane: &Plane,
    links: &[usize],
    map: &'a dyn Fn(Vec2) -> Point3,
    care: &dyn Fn(Vec2) -> bool,
) -> Result<Sheet<'a>> {
    let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &k in links {
        for p in plane.points(k) {
            lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
    }
    if !(hi.x > lo.x && hi.y > lo.y) {
        return Err(Error::Numerical("a face of a sweep spans nothing".into()));
    }
    let sites: Vec<Vec2> = plane.nodes.iter().zip(&plane.ids).filter(|(_, id)| id.is_some()).map(|(q, _)| *q).collect();
    Ok(Sheet { surface: fit::surface(map, lo, hi, ctx.size, care, &sites)?, map })
}

/// The face `region` of `plane` makes on `sheet`, its outside the way `outward` points at the
/// region's point `at`, and whether it folds back on itself.
pub(crate) fn face(
    ctx: &Ctx,
    plane: &Plane,
    region: &Region,
    sheet: &Sheet,
    at: Vec2,
    outward: Vec3,
    feature: &str,
) -> Result<(OutFace, bool)> {
    let (surface, map) = (sheet.surface.clone(), sheet.map);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &(k, _) in region.loops.iter().flatten() {
        for p in plane.points(k) {
            lo = lo.min(p.y);
            hi = hi.max(p.y);
        }
    }
    let h = Vec2::new(1e-6 * (ctx.span.1 - ctx.span.0), 1e-6 * (hi - lo).max(f64::MIN_POSITIVE)); // tol: relative, a central difference step
    let normal = |q: Vec2| {
        let dx = map(q + Vec2::new(h.x, 0.0)) - map(q - Vec2::new(h.x, 0.0));
        let dy = map(q + Vec2::new(0.0, h.y)) - map(q - Vec2::new(0.0, h.y));
        dx.cross(dy)
    };
    let here = normal(at);
    let flip = here.dot(outward) < 0.0;
    // Whether the map turns over inside the face, which then folds back on itself: the envelope
    // has a cusp there, past which it lies inside the solid. Neighbouring samples are compared,
    // as the normal of a face winding round may itself turn right round.
    let (xlo, xhi) = (ctx.span.0, ctx.span.1);
    let n = 64;
    let sample = |i: usize, j: usize| {
        let q = Vec2::new(xlo + (xhi - xlo) * i as f64 / n as f64, lo + (hi - lo) * j as f64 / n as f64);
        graph::holds(&plane.links, region, q).then(|| normal(q))
    };
    let grid: Vec<Vec<Option<Vec3>>> = (1..n).map(|i| (1..n).map(|j| sample(i, j)).collect()).collect();
    let mut folds = false;
    for (i, row) in grid.iter().enumerate() {
        for (j, cell) in row.iter().enumerate() {
            let Some(a) = *cell else { continue };
            let below = grid.get(i + 1).and_then(|r| r.get(j)).copied().flatten();
            let beside = row.get(j + 1).copied().flatten();
            if [below, beside].iter().flatten().any(|b| a.dot(*b) < 0.0) {
                folds = true;
            }
        }
    }
    // A region far thinner than it is long, as where a cylinder's grazing curve runs nearly along
    // its rulings and spans almost no `u`, is a sliver of the plane on a surface stretched across
    // it; such a face is refused.
    let ring: Vec<Vec2> =
        graph::outline(&plane.links, region).iter().map(|p| Vec2::new(p.x / plane.scale().x, p.y / plane.scale().y)).collect();
    let pairs = || ring.iter().copied().zip(ring.iter().copied().cycle().skip(1));
    let area: f64 = pairs().map(|(a, b)| a.cross(b)).sum::<f64>().abs() * 0.5;
    let perimeter: f64 = pairs().map(|(a, b)| a.dist(b)).sum();
    if area < 1e-4 * perimeter * perimeter { // tol: a share of the plane, a sliver
        return Err(Error::Unsupported(
            "a sweep along a motion whose velocity changes on the body, where a face's grazing \
             curve runs nearly along the face's second parameter"
                .into(),
        ));
    }
    let fitted = matches!(surface, Surface::Nurbs(_));
    let uv_of = |q: Vec2, p: Point3| if fitted { q } else { surface.project(p) };
    let uv = uv_of(at, map(at));
    let reversed = surface.normal(uv.x, uv.y).dot(outward) < 0.0;
    let missing = |what: &str| Error::Numerical(format!("a face of a sweep names a {what} that is not there"));
    let mut loops = Vec::with_capacity(region.loops.len());
    for lp in &region.loops {
        let mut order: Vec<(usize, bool)> = lp.clone();
        if flip {
            order.reverse();
            for x in &mut order {
                x.1 = !x.1;
            }
        }
        let mut trims = Vec::with_capacity(order.len());
        for (k, dir) in order {
            let link = plane.links.get(k).ok_or_else(|| missing("link"))?;
            let (a, b) = if dir { (link.a, link.b) } else { (link.b, link.a) };
            // On a surface fitted at the plane's own parameters a piece along a line of the plane
            // has exact parameters there, and any other piece the spline through its points there:
            // where the map nearly drops rank, projection lands on the wrong foot.
            let (pid, along, uvmap) = match *plane.along.get(k).ok_or_else(|| missing("link"))? {
                Along::Piece(pid, along) if fitted => (pid, along, exact_map(ctx, plane, k, pid, along, &surface)),
                Along::Piece(pid, along) => (pid, along, UvMap::Projected),
                Along::Line { piece, origin, dir } if fitted => (piece, true, UvMap::Affine { origin, dir }),
                Along::Line { piece, .. } => (piece, true, UvMap::Projected),
            };
            let (Some(Some(va)), Some(Some(vb))) = (plane.ids.get(a), plane.ids.get(b)) else {
                return Err(Error::Numerical("a face of a sweep has a corner that is no vertex".into()));
            };
            let (va, vb) = (*va, *vb);
            let forward = dir == along;
            let pg = ctx.pieces.get(pid).ok_or_else(|| missing("piece"))?;
            let (t0, t1) = if forward { (pg.range.0, pg.range.1) } else { (pg.range.1, pg.range.0) };
            let node = |i: usize| plane.nodes.get(i).copied().unwrap_or(Vec2::ZERO);
            let vertex = |v: usize| ctx.pool.get(v).copied().ok_or_else(|| missing("vertex"));
            trims.push(Trim {
                piece: pid,
                forward,
                curve: pg.curve.clone(),
                pole: vertex(va)?,
                t0,
                t1,
                map: uvmap,
                uv0: uv_of(node(a), vertex(va)?),
                uv1: uv_of(node(b), vertex(vb)?),
                v0: va,
                v1: vb,
            });
        }
        loops.push(trims);
    }
    let names: BTreeSet<FaceName> = [FaceName::new(feature, FaceName::SIDE)].into();
    let face = OutFace { surface, reversed, names, loops, memo: None, side: None };
    Ok((face, folds))
}

/// The map of link `k` of `plane`, along piece `pid` (`along` its parameter or against it), on
/// `surface` fitted at the plane's own parameters: the spline through the link's points.
fn exact_map(ctx: &Ctx, plane: &Plane, k: usize, pid: usize, along: bool, surface: &Surface) -> UvMap {
    let (Some(link), Some(pg)) = (plane.links.get(k), ctx.pieces.get(pid)) else {
        return UvMap::Projected;
    };
    let Some(curve) = &pg.curve else {
        return UvMap::Projected;
    };
    let mut pts = link.pts.clone();
    if let (Some(slot), Some(&node)) = (pts.first_mut(), plane.nodes.get(link.a)) {
        *slot = node;
    }
    if let (Some(slot), Some(&node)) = (pts.last_mut(), plane.nodes.get(link.b)) {
        *slot = node;
    }
    if !along {
        pts.reverse();
    }
    match fit_spline(surface, curve, pg.range, &pts) {
        Some(s) => UvMap::Fitted(Rc::new(s)),
        None => UvMap::Projected,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64) -> Vec2 {
        Vec2::new(x, y)
    }

    /// A plane of 4 x 2 with its four corners as nodes and a link across the middle: two regions of 4 each, whose
    /// points `inside` finds; a vertex named twice at one place is one node, at another place a second.
    #[test]
    fn a_plane_with_a_link_across_it_has_two_regions_and_nodes_are_shared_by_vertex() {
        let mut p = Plane::new(v(4.0, 2.0));
        let n: Vec<usize> = [v(0.0, 0.0), v(2.0, 0.0), v(4.0, 0.0), v(4.0, 2.0), v(2.0, 2.0), v(0.0, 2.0)]
            .iter()
            .enumerate()
            .map(|(i, q)| p.node(*q, Some(i)))
            .collect();
        for (a, b, along) in [(0, 1, 0), (1, 2, 1), (2, 3, 2), (3, 4, 3), (4, 5, 4), (5, 0, 5), (1, 4, 6)] {
            let pts = vec![p.nodes[n[a]], p.nodes[n[b]]];
            p.link(n[a], n[b], pts, Along::Piece(along, true));
        }
        let regions = p.regions(0.01).unwrap();
        assert_eq!(regions.len(), 2);
        for r in &regions {
            let at = p.inside(r, 0.01).unwrap();
            assert!(graph::holds(&p.links, r, at));
        }
        // The same vertex at the same place: one node. At another place (a seam): a new one.
        let again = p.node(v(0.0, 0.0), Some(0));
        assert_eq!(again, n[0]);
        let seam = p.node(v(4.0, 0.0), Some(0));
        assert_ne!(seam, n[0]);
        assert_eq!(p.scale(), v(4.0, 2.0));
        // A link of one node to itself with no points between is not added.
        let before = p.links.len();
        p.link(seam, seam, vec![v(4.0, 0.0), v(4.0, 0.0)], Along::Piece(9, true));
        assert_eq!(p.links.len(), before);
    }
}
