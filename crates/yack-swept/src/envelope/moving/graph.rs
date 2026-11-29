// yack: the faces of a graph drawn in a rectangle of parameters, each link a polyline between two nodes (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/moving/graph.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; every read checked (no indexing, no expect: a half-link missing from its node is an
//   `Error::Numerical`); visibility pub(crate); tests are new: a square split by a link, and a square with a hole, against areas.
//! The faces of a graph drawn in a rectangle of parameters: each link a polyline between two nodes,
//! the faces traced with their inside on the left of their links, and each hole placed in the
//! smallest face around it.

use yack_base::kernel::{Error, Result};
use yack_math::kernel::Vec2;

/// A polyline from node `a` to node `b`, its first and last points theirs.
pub(crate) struct Link {
    pub a: usize,
    pub b: usize,
    pub pts: Vec<Vec2>,
}

/// A face: its outer loop, then its holes, each as its links and whether each runs from `a` to `b`.
pub(crate) struct Region {
    pub loops: Vec<Vec<(usize, bool)>>,
}

fn points(links: &[Link], lp: &[(usize, bool)]) -> Vec<Vec2> {
    let mut out = Vec::new();
    for &(k, fwd) in lp {
        let Some(link) = links.get(k) else { continue };
        let pts = &link.pts;
        if fwd {
            out.extend(pts.iter().take(pts.len().saturating_sub(1)));
        } else {
            out.extend(pts.iter().skip(1).rev());
        }
    }
    out
}

/// The consecutive pairs of `poly` round the loop.
fn edges(poly: &[Vec2]) -> impl Iterator<Item = (Vec2, Vec2)> + '_ {
    poly.iter().copied().zip(poly.iter().copied().cycle().skip(1))
}

fn area(poly: &[Vec2]) -> f64 {
    edges(poly).map(|(a, b)| a.cross(b)).sum::<f64>() * 0.5
}

fn contains(poly: &[Vec2], p: Vec2) -> bool {
    let mut inside = false;
    for (a, b) in edges(poly) {
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            inside = !inside;
        }
    }
    inside
}

/// The direction a link leaves its node along, read some way along it so links that leave
/// almost together are told apart.
fn heading(pts: &[Vec2], reach: f64) -> f64 {
    let (Some(&start), Some(&second)) = (pts.first(), pts.get(1)) else {
        return 0.0;
    };
    let total: f64 = pts.windows(2).map(|w| match w {
        [a, b] => a.dist(*b),
        _ => 0.0,
    }).sum();
    let want = (total / 3.0).min(reach);
    let mut q = second;
    for &p in pts.iter().skip(1) {
        q = p;
        if p.dist(start) >= want {
            break;
        }
    }
    let d = q - start;
    d.y.atan2(d.x)
}

fn unclosed() -> Error {
    Error::Numerical("a face of a sweep's parameter graph does not close".into())
}

/// The faces of the graph of `links` between `nodes`, bounded ones only. `reach` is a length in
/// the plane small against its features.
pub(crate) fn regions(nodes: &[Vec2], links: &[Link], reach: f64) -> Result<Vec<Region>> {
    let half = links.len() * 2;
    let origin = |h: usize| links.get(h / 2).map_or(0, |l| if h.is_multiple_of(2) { l.a } else { l.b });
    let pts_of = |h: usize| -> Vec<Vec2> {
        let p = links.get(h / 2).map(|l| l.pts.clone()).unwrap_or_default();
        if h.is_multiple_of(2) { p } else { p.into_iter().rev().collect() }
    };
    let mut around: Vec<Vec<(f64, usize)>> = vec![Vec::new(); nodes.len()];
    for h in 0..half {
        if let Some(list) = around.get_mut(origin(h)) {
            list.push((heading(&pts_of(h), reach), h));
        }
    }
    for list in &mut around {
        list.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
    let next = |h: usize| -> Option<usize> {
        let twin = h ^ 1;
        let list = around.get(origin(twin))?;
        let i = list.iter().position(|x| x.1 == twin)?;
        list.get((i + list.len() - 1) % list.len()).map(|x| x.1)
    };
    let mut seen = vec![false; half];
    let mut cycles: Vec<Vec<(usize, bool)>> = Vec::new();
    for h0 in 0..half {
        if seen.get(h0).copied().unwrap_or(true) {
            continue;
        }
        let mut cyc = Vec::new();
        let mut h = h0;
        while !seen.get(h).copied().unwrap_or(true) {
            if let Some(s) = seen.get_mut(h) {
                *s = true;
            }
            cyc.push((h / 2, h % 2 == 0));
            h = next(h).ok_or_else(unclosed)?;
            if cyc.len() > half {
                return Err(unclosed());
            }
        }
        if h != h0 {
            return Err(unclosed());
        }
        cycles.push(cyc);
    }
    let polys: Vec<Vec<Vec2>> = cycles.iter().map(|c| points(links, c)).collect();
    let areas: Vec<f64> = polys.iter().map(|p| area(p)).collect();
    let mut regions: Vec<Region> = Vec::new();
    let mut index = vec![usize::MAX; cycles.len()];
    for (i, c) in cycles.iter().enumerate() {
        if areas.get(i).copied().unwrap_or(0.0) > 0.0 {
            if let Some(slot) = index.get_mut(i) {
                *slot = regions.len();
            }
            regions.push(Region { loops: vec![c.clone()] });
        }
    }
    for (i, c) in cycles.iter().enumerate() {
        if areas.get(i).copied().unwrap_or(0.0) > 0.0 {
            continue;
        }
        // A point just to the left of the cycle's longest segment, on the side of the face it
        // bounds: inside a face around it for a hole, outside everything for the plane's border.
        let Some(poly) = polys.get(i) else { continue };
        let Some((a, b)) = edges(poly).max_by(|x, y| x.0.dist(x.1).total_cmp(&y.0.dist(y.1))) else {
            continue;
        };
        let p = a.lerp(b, 0.5) + (b - a).perp() * 1e-6; // tol: a hair left of the segment's middle
        let host = (0..cycles.len())
            .filter(|&k| {
                areas.get(k).copied().unwrap_or(0.0) > 0.0 && polys.get(k).is_some_and(|q| contains(q, p))
            })
            .min_by(|&a, &b| {
                areas.get(a).copied().unwrap_or(f64::INFINITY).total_cmp(&areas.get(b).copied().unwrap_or(f64::INFINITY))
            });
        if let Some(k) = host
            && let Some(region) = index.get(k).and_then(|&r| regions.get_mut(r))
        {
            region.loops.push(c.clone());
        }
    }
    Ok(regions)
}

/// The loops of `region` as polygons, outer first.
fn polygons(links: &[Link], region: &Region) -> Vec<Vec<Vec2>> {
    region.loops.iter().map(|l| points(links, l)).collect()
}

/// The points of `region`'s outer loop in order.
pub(crate) fn outline(links: &[Link], region: &Region) -> Vec<Vec2> {
    region.loops.first().map(|l| points(links, l)).unwrap_or_default()
}

/// Whether `p` lies inside `region`: inside its outer loop and outside its holes.
pub(crate) fn holds(links: &[Link], region: &Region, p: Vec2) -> bool {
    let polys = polygons(links, region);
    match polys.split_first() {
        Some((outer, holes)) => contains(outer, p) && !holes.iter().any(|h| contains(h, p)),
        None => false,
    }
}

/// A point inside `region`, a hair to the left of one of its links.
pub(crate) fn inside(links: &[Link], region: &Region, reach: f64) -> Option<Vec2> {
    let within = |p: Vec2| holds(links, region, p);
    for lp in &region.loops {
        for &(k, fwd) in lp {
            let Some(link) = links.get(k) else { continue };
            for w in link.pts.windows(2) {
                let &[w0, w1] = w else { continue };
                let (a, b) = if fwd { (w0, w1) } else { (w1, w0) };
                let d = b - a;
                let len = d.norm();
                if len <= 0.0 {
                    continue;
                }
                for f in [1e-3, 1e-2, 1e-1] { // tol: shares of the reach, the hair's steps
                    let p = a.lerp(b, 0.5) + d.perp() * (f * reach.min(len) / len);
                    if within(p) {
                        return Some(p);
                    }
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64) -> Vec2 {
        Vec2::new(x, y)
    }

    /// A 4 x 2 rectangle with its nodes at the corners and a link across the middle: two 2 x 2 faces.
    #[test]
    fn a_link_across_a_rectangle_makes_two_squares() {
        let nodes = [v(0.0, 0.0), v(4.0, 0.0), v(4.0, 2.0), v(0.0, 2.0), v(2.0, 0.0), v(2.0, 2.0)];
        let link = |a: usize, b: usize| Link { a, b, pts: vec![nodes[a], nodes[b]] };
        let links = vec![link(0, 4), link(4, 1), link(1, 2), link(2, 5), link(5, 3), link(3, 0), link(4, 5)];
        let regions = regions(&nodes, &links, 0.1).unwrap();
        assert_eq!(regions.len(), 2);
        let mut areas: Vec<f64> = regions.iter().map(|r| area(&outline(&links, r))).collect();
        areas.sort_by(f64::total_cmp);
        assert!((areas[0] - 4.0).abs() < 1e-12 && (areas[1] - 4.0).abs() < 1e-12, "{areas:?}");
        // A point of each face is in it and in the other not.
        let left = regions.iter().position(|r| holds(&links, r, v(1.0, 1.0))).unwrap();
        assert!(!holds(&links, &regions[1 - left], v(1.0, 1.0)) && holds(&links, &regions[1 - left], v(3.0, 1.0)));
        let p = inside(&links, &regions[left], 0.1).unwrap();
        assert!(holds(&links, &regions[left], p));
    }

    /// A 4 x 4 square with a 1 x 1 square inside it, not joined: the inner square is a face of its own, and
    /// the outer one has it as a hole: an outline of 16, holding a point beside the hole and not one in it.
    #[test]
    fn a_closed_link_inside_a_square_is_a_hole_of_its_face() {
        let nodes = [v(0.0, 0.0), v(4.0, 0.0), v(4.0, 4.0), v(0.0, 4.0), v(1.5, 1.5), v(2.5, 1.5), v(2.5, 2.5), v(1.5, 2.5)];
        let link = |a: usize, b: usize| Link { a, b, pts: vec![nodes[a], nodes[b]] };
        let links = vec![
            link(0, 1), link(1, 2), link(2, 3), link(3, 0),
            link(4, 5), link(5, 6), link(6, 7), link(7, 4),
        ];
        let regions = regions(&nodes, &links, 0.1).unwrap();
        assert_eq!(regions.len(), 2);
        let face = regions.iter().find(|r| r.loops.len() == 2).unwrap();
        assert!((area(&outline(&links, face)) - 16.0).abs() < 1e-12);
        assert!(holds(&links, face, v(0.5, 0.5)) && !holds(&links, face, v(2.0, 2.0)));
        let inner = regions.iter().find(|r| r.loops.len() == 1).unwrap();
        assert!((area(&outline(&links, inner)) - 1.0).abs() < 1e-12 && holds(&links, inner, v(2.0, 2.0)));
    }
}
