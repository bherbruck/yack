// yack: where the swept solid's boundary crosses a face, on a grid of the face's parameters (marching squares) (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/trim/contour.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; BTreeMap for HashMap; no indexing (checked reads: a missing node reads as not reached);
//   the plain-search hook and `false_position` dropped (a test hook upstream); `// tol:` marks; tests are new, on a closed form.
//! Where the swept solid's boundary crosses a face, found on a grid of the face's parameters as
//! marching squares finds a contour (W. E. Lorensen and H. E. Cline, "Marching cubes: a high
//! resolution 3D surface construction algorithm", SIGGRAPH 1987, here in two dimensions): each
//! grid line whose ends the moving body reaches differently is cut where it changes, by bisection,
//! and the cuts in each cell are joined.

use std::collections::BTreeMap;

use yack_geom::Surface;
use yack_math::kernel::{Point3, Vec2};

use super::brent;
use super::reach::Reach;

/// Points of the parameter plane in order along one curve where the reached part of the face
/// begins: open between two ends on the grid's border, or closed, its last point its first.
pub(crate) struct Chain {
    pub uvs: Vec<Vec2>,
    pub closed: bool,
}

/// A rectangle of the parameter plane as a grid of `n` cells each way.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Grid {
    pub lo: Vec2,
    pub hi: Vec2,
    pub n: (usize, usize),
}

impl Grid {
    fn node(&self, i: usize, j: usize) -> Vec2 {
        Vec2::new(
            self.lo.x + (self.hi.x - self.lo.x) * i as f64 / self.n.0 as f64,
            self.lo.y + (self.hi.y - self.lo.y) * j as f64 / self.n.1 as f64,
        )
    }

    /// A cell's width each way.
    pub(crate) fn cell(&self) -> Vec2 {
        Vec2::new(
            (self.hi.x - self.lo.x) / self.n.0 as f64,
            (self.hi.y - self.lo.y) / self.n.1 as f64,
        )
    }
}

/// Whether the body reaches the point of `s` at `uv`.
pub(crate) fn held(s: &Surface, reach: &Reach, uv: Vec2) -> bool {
    reach.holds(s.eval(uv.x, uv.y))
}

/// The point between `a` and `b`, which the body reaches differently, where that changes.
pub(crate) fn cut(s: &Surface, reach: &Reach, a: Vec2, b: Vec2, at_a: bool) -> Vec2 {
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..52 {
        let mid = 0.5 * (lo + hi);
        if held(s, reach, a.lerp(b, mid)) == at_a {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    a.lerp(b, 0.5 * (lo + hi))
}

/// The chains over `grid` of `s`, and whether the body reaches each node.
pub(crate) fn chains(s: &Surface, reach: &Reach, grid: Grid) -> (Vec<Chain>, Vec<bool>) {
    let (nx, ny) = grid.n;
    let at = |i: usize, j: usize| i * (ny + 1) + j;
    let vals: Vec<bool> = (0..=nx)
        .flat_map(|i| (0..=ny).map(move |j| (i, j)))
        .map(|(i, j)| held(s, reach, grid.node(i, j)))
        .collect();
    let val = |i: usize, j: usize| vals.get(at(i, j)).copied().unwrap_or(false);
    let mut pts: Vec<Vec2> = Vec::new();
    let mut along_x: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut along_y: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for i in 0..=nx {
        for j in 0..=ny {
            let v = val(i, j);
            if i < nx && v != val(i + 1, j) {
                pts.push(cut(s, reach, grid.node(i, j), grid.node(i + 1, j), v));
                along_x.insert((i, j), pts.len() - 1);
            }
            if j < ny && v != val(i, j + 1) {
                pts.push(cut(s, reach, grid.node(i, j), grid.node(i, j + 1), v));
                along_y.insert((i, j), pts.len() - 1);
            }
        }
    }
    let mut links: Vec<(usize, usize)> = Vec::new();
    let cell = grid.cell();
    for i in 0..nx {
        for j in 0..ny {
            let sides = [
                along_x.get(&(i, j)),
                along_y.get(&(i + 1, j)),
                along_x.get(&(i, j + 1)),
                along_y.get(&(i, j)),
            ];
            let found: Vec<usize> = sides.iter().filter_map(|s| s.copied()).collect();
            match found.as_slice() {
                [a, b] => links.push((*a, *b)),
                [b, r, t, l] => {
                    let (b, r, t, l) = (*b, *r, *t, *l);
                    // Two corners across the cell reached, the other two not: the middle of the
                    // cell says which pair it joins.
                    let centre = grid.node(i, j) + cell * 0.5;
                    if held(s, reach, centre) == val(i, j) {
                        links.push((b, r));
                        links.push((t, l));
                    } else {
                        links.push((b, l));
                        links.push((r, t));
                    }
                }
                _ => {}
            }
        }
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); pts.len()];
    for (k, &(a, b)) in links.iter().enumerate() {
        for end in [a, b] {
            if let Some(list) = adj.get_mut(end) {
                list.push(k);
            }
        }
    }
    let mut used = vec![false; links.len()];
    let mut out = Vec::new();
    let point = |k: usize| pts.get(k).copied().unwrap_or(Vec2::ZERO);
    let walk = |start: usize, first: usize, used: &mut Vec<bool>| -> (Vec<Vec2>, bool) {
        let mut path = vec![point(start)];
        let (mut node, mut link) = (start, first);
        loop {
            if let Some(u) = used.get_mut(link) {
                *u = true;
            }
            let (a, b) = links.get(link).copied().unwrap_or((node, node));
            node = if a == node { b } else { a };
            path.push(point(node));
            if node == start {
                return (path, true);
            }
            let next = adj
                .get(node)
                .and_then(|list| list.iter().find(|&&k| !used.get(k).copied().unwrap_or(true)));
            match next {
                Some(&k) => link = k,
                None => return (path, false),
            }
        }
    };
    for (p, ends) in adj.iter().enumerate() {
        if let [only] = ends.as_slice()
            && !used.get(*only).copied().unwrap_or(true)
        {
            let (uvs, closed) = walk(p, *only, &mut used);
            out.push(Chain { uvs, closed });
        }
    }
    for k in 0..links.len() {
        if !used.get(k).copied().unwrap_or(true) {
            let start = links.get(k).map_or(0, |l| l.0);
            let (uvs, closed) = walk(start, k, &mut used);
            out.push(Chain { uvs, closed });
        }
    }
    (out, vals)
}

/// The point where the reached part of the face begins nearest `uv` across the direction `dir`,
/// looked for within `span` each way, if it is there.
pub(crate) fn settle(s: &Surface, reach: &Reach, uv: Vec2, dir: Vec2, span: f64) -> Option<Vec2> {
    // How deep the body reaches, less the hair: it rises through zero where the reach begins.
    let g = |p: Point3| reach.deepest(p) - reach.hair;
    settle_on(s, &g, uv, dir, span)
}

/// The point nearest `uv` across the direction `dir`, within `span` each way, where `g` of the
/// face's point changes sign, if there is one: the sign change is bracketed within `1e-14` of the
/// reach it was looked for in, by Brent's root finder (Brent 1973, ch. 4), which a corner of the
/// function, where two places along the path reach equally deep, cannot stall.
pub(crate) fn settle_on(
    s: &Surface,
    g: &dyn Fn(Point3) -> f64,
    uv: Vec2,
    dir: Vec2,
    span: f64,
) -> Option<Vec2> {
    let mut at = |x: f64| {
        let q = uv + dir * x;
        g(s.eval(q.x, q.y))
    };
    let mut r = span;
    for _ in 0..4 {
        let (g0, g1) = (at(-r), at(r));
        if (g0 > 0.0) != (g1 > 0.0) {
            let x = brent::root(&mut at, (-r, g0), (r, g1), 1e-14 * r); // tol: relative, the bracket on the sign change
            return Some(uv + dir * x);
        }
        r *= 2.0;
    }
    None
}

#[cfg(test)]
mod tests {
    use yack_build::primitive;
    use yack_math::kernel::{Frame, Vec3};

    use super::*;
    use crate::envelope::motion::Motion;

    /// A ball of radius 1 slid 4 along x sweeps a capsule. On the plane z = 0.5 its boundary is the
    /// stadium of half-width sqrt(1 - 0.25): its chains are one closed curve, and a node is reached
    /// where it lies within that half-width of the segment.
    #[test]
    fn the_contour_of_a_slid_ball_on_a_plane_is_the_capsule_section() {
        let ball = primitive::sphere(&Frame::WORLD, 1.0, "b").unwrap();
        let motion = Motion::Slide(Vec3::new(4.0, 0.0, 0.0));
        let reach = Reach::new(&ball, &motion, (0.0, 1.0)).unwrap();
        let plane = Surface::Plane(yack_geom::Plane { frame: Frame::WORLD.translated(Vec3::new(0.0, 0.0, 0.5)) });
        let grid = Grid { lo: Vec2::new(-2.0, -2.0), hi: Vec2::new(6.0, 2.0), n: (64, 32) };
        let (chains, vals) = chains(&plane, &reach, grid);
        assert_eq!(vals.len(), 65 * 33);
        assert_eq!(chains.len(), 1);
        let chain = chains.first().unwrap();
        assert!(chain.closed);
        // Every point of the chain is on the stadium: at the half-width from the segment (0..4, 0).
        let half = 0.75f64.sqrt();
        for uv in &chain.uvs {
            let near = Vec2::new(uv.x.clamp(0.0, 4.0), 0.0).dist(*uv);
            assert!((near - half).abs() < 1e-9, "{uv:?}: {near}");
        }
        // `settle`: across y from a point a little inside the stadium, the boundary is the half-width out.
        let at = settle(&plane, &reach, Vec2::new(2.0, 0.8), Vec2::new(0.0, 1.0), 0.5).unwrap();
        assert!((at.y - half).abs() < 1e-9 && (at.x - 2.0).abs() < 1e-12, "{at:?}");
    }
}
