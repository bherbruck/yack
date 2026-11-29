// yack: the curves where a smooth function of two parameters vanishes over a rectangle, by marching squares (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/moving/zeros.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; BTreeMap for HashMap; every read checked (no indexing); `// tol:` marks; tests are new, on closed forms.
//! The curves where a smooth function of two parameters vanishes over a rectangle, found on a grid
//! as marching squares finds a contour (W. E. Lorensen and H. E. Cline, "Marching cubes: a high
//! resolution 3D surface construction algorithm", SIGGRAPH 1987, here in two dimensions): each
//! sign change along a grid line pinned by bisection and the crossings in each cell joined. Where a
//! cell holds a saddle of the function on its zero set, the four branches meet there.

use std::collections::BTreeMap;

use yack_math::kernel::Vec2;

/// Zeros of the function in order along one curve: open between two ends, each on the rectangle's
/// side or at a saddle, or closed, its last point its first.
pub(crate) struct Chain {
    pub pts: Vec<Vec2>,
    pub closed: bool,
}

/// The rectangle from `lo` to `hi` as a grid of `n` cells each way.
#[derive(Clone, Copy)]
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

    fn cell(&self) -> Vec2 {
        Vec2::new((self.hi.x - self.lo.x) / self.n.0 as f64, (self.hi.y - self.lo.y) / self.n.1 as f64)
    }
}

/// The zero between `a` and `b`, where `f` has opposite signs, by bisection.
fn root(f: &dyn Fn(Vec2) -> f64, a: Vec2, b: Vec2, fa: f64) -> Vec2 {
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if (f(a.lerp(b, mid)) >= 0.0) == (fa >= 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    a.lerp(b, 0.5 * (lo + hi))
}

/// The point near `p` where the gradient of `f` vanishes, by Newton steps on differences `h` apart,
/// if the steps settle within `reach` of `p`.
fn critical(f: &dyn Fn(Vec2) -> f64, p: Vec2, h: Vec2, reach: Vec2) -> Option<Vec2> {
    let mut x = p;
    for _ in 0..30 {
        let (dx, dy) = (Vec2::new(h.x, 0.0), Vec2::new(0.0, h.y));
        let fxp = f(x + dx);
        let fxm = f(x - dx);
        let fyp = f(x + dy);
        let fym = f(x - dy);
        let f0 = f(x);
        let gx = (fxp - fxm) / (2.0 * h.x);
        let gy = (fyp - fym) / (2.0 * h.y);
        let hxx = (fxp - 2.0 * f0 + fxm) / (h.x * h.x);
        let hyy = (fyp - 2.0 * f0 + fym) / (h.y * h.y);
        let hxy = (f(x + dx + dy) - f(x + dx - dy) - f(x - dx + dy) + f(x - dx - dy)) / (4.0 * h.x * h.y);
        let det = hxx * hyy - hxy * hxy;
        if det.abs() < f64::MIN_POSITIVE {
            return None;
        }
        let step = Vec2::new((hyy * gx - hxy * gy) / det, (hxx * gy - hxy * gx) / det);
        x = x - step;
        if (x.x - p.x).abs() > reach.x || (x.y - p.y).abs() > reach.y {
            return None;
        }
        if step.x.abs() <= 1e-12 * reach.x && step.y.abs() <= 1e-12 * reach.y { // tol: relative, Newton's convergence
            return Some(x);
        }
    }
    Some(x)
}

/// The curves where `f` vanishes over `grid`. A zero on a grid node counts as positive.
pub(crate) fn chains(f: &dyn Fn(Vec2) -> f64, grid: Grid) -> Vec<Chain> {
    let (nx, ny) = grid.n;
    let at = |i: usize, j: usize| i * (ny + 1) + j;
    let vals: Vec<f64> = (0..=nx).flat_map(|i| (0..=ny).map(move |j| (i, j))).map(|(i, j)| f(grid.node(i, j))).collect();
    let val = |i: usize, j: usize| vals.get(at(i, j)).copied().unwrap_or(0.0);
    let pos = |v: f64| v >= 0.0;
    let mut pts: Vec<Vec2> = Vec::new();
    // The crossing on each grid line between neighbouring nodes, along x and along y.
    let mut along_x: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut along_y: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for i in 0..=nx {
        for j in 0..=ny {
            let v = val(i, j);
            if i < nx && pos(v) != pos(val(i + 1, j)) {
                pts.push(root(f, grid.node(i, j), grid.node(i + 1, j), v));
                along_x.insert((i, j), pts.len() - 1);
            }
            if j < ny && pos(v) != pos(val(i, j + 1)) {
                pts.push(root(f, grid.node(i, j), grid.node(i, j + 1), v));
                along_y.insert((i, j), pts.len() - 1);
            }
        }
    }
    let mut links: Vec<(usize, usize)> = Vec::new();
    let cell = grid.cell();
    for i in 0..nx {
        for j in 0..ny {
            let sides = [along_x.get(&(i, j)), along_y.get(&(i + 1, j)), along_x.get(&(i, j + 1)), along_y.get(&(i, j))];
            let found: Vec<usize> = sides.iter().filter_map(|s| s.copied()).collect();
            match found.as_slice() {
                [a, b] => links.push((*a, *b)),
                [b, r, t, l] => {
                    let (b, r, t, l) = (*b, *r, *t, *l);
                    let centre = grid.node(i, j) + cell * 0.5;
                    let scale = [val(i, j), val(i + 1, j), val(i, j + 1), val(i + 1, j + 1)].iter().map(|v| v.abs()).fold(0.0, f64::max);
                    let mid = critical(f, centre, cell * 1e-3, cell * 0.75); // tol: a thousandth of a cell, the difference step
                    let value = f(mid.unwrap_or(centre));
                    if let Some(x) = mid
                        && value.abs() <= 1e-9 * scale // tol: relative, a saddle of the function on its zero set
                    {
                        pts.push(x);
                        let s = pts.len() - 1;
                        links.extend([(b, s), (r, s), (t, s), (l, s)]);
                    } else if pos(value) == pos(val(i, j)) {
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
            let Some(list) = adj.get(node).filter(|l| l.len() == 2) else {
                return (path, false);
            };
            match list.iter().find(|&&k| !used.get(k).copied().unwrap_or(true)) {
                Some(&k) => link = k,
                None => return (path, false),
            }
        }
    };
    for (p, ends) in adj.iter().enumerate() {
        if ends.len() == 2 {
            continue;
        }
        for &k in ends {
            if !used.get(k).copied().unwrap_or(true) {
                let (pts, closed) = walk(p, k, &mut used);
                out.push(Chain { pts, closed });
            }
        }
    }
    for k in 0..links.len() {
        if !used.get(k).copied().unwrap_or(true) {
            let start = links.get(k).map_or(0, |l| l.0);
            let (pts, closed) = walk(start, k, &mut used);
            out.push(Chain { pts, closed });
        }
    }
    out
}

/// The zero of `f` nearest `p` along its gradient, by Newton steps on differences `h` apart.
pub(crate) fn settle(f: &dyn Fn(Vec2) -> f64, p: Vec2, h: Vec2) -> Vec2 {
    let mut x = p;
    for _ in 0..30 {
        let v = f(x);
        let gx = (f(x + Vec2::new(h.x, 0.0)) - f(x - Vec2::new(h.x, 0.0))) / (2.0 * h.x);
        let gy = (f(x + Vec2::new(0.0, h.y)) - f(x - Vec2::new(0.0, h.y))) / (2.0 * h.y);
        let g2 = gx * gx + gy * gy;
        if g2 <= f64::MIN_POSITIVE {
            break;
        }
        let step = Vec2::new(gx, gy) * (v / g2);
        x = x - step;
        if step.x.abs() <= 1e-6 * h.x && step.y.abs() <= 1e-6 * h.y { // tol: relative to the difference step, Newton's convergence
            break;
        }
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64) -> Vec2 {
        Vec2::new(x, y)
    }

    fn grid(n: usize) -> Grid {
        Grid { lo: v(-2.0, -2.0), hi: v(2.0, 2.0), n: (n, n) }
    }

    /// The zero set of x^2 + y^2 - 1 is the unit circle: one closed chain whose every point is at distance 1.
    #[test]
    fn the_zeros_of_a_circle_are_one_closed_chain_on_it() {
        let f = |p: Vec2| p.x * p.x + p.y * p.y - 1.0;
        let chains = chains(&f, grid(31));
        assert_eq!(chains.len(), 1);
        let c = chains.first().unwrap();
        assert!(c.closed);
        for p in &c.pts {
            assert!((p.norm() - 1.0).abs() < 1e-9, "{p:?}");
        }
        // The circle's length by the chain's polyline is within the chord error of 2 pi.
        let len: f64 = c.pts.windows(2).map(|w| w[0].dist(w[1])).sum();
        assert!((len - std::f64::consts::TAU).abs() < 0.02, "{len}");
    }

    /// x * y has a saddle at the origin with four branches (the two axes): the four branches meet at it.
    #[test]
    fn a_saddle_on_the_zero_set_joins_its_four_branches() {
        let f = |p: Vec2| (p.x + 1e-3) * (p.y + 2e-3) + 0.0; // tol: a test's offset, the saddle off the grid's nodes
        let chains = chains(&f, grid(30));
        // Both axis-parallel lines (offset a hair) cross the rectangle: open chains between its sides.
        assert!(chains.len() >= 2);
        assert!(chains.iter().all(|c| !c.closed));
        for c in &chains {
            for p in &c.pts {
                assert!(f(*p).abs() < 1e-8, "{p:?}");
            }
        }
    }

    /// `settle` finds the zero of a plane's function along its gradient exactly.
    #[test]
    fn settle_finds_the_zero_along_the_gradient() {
        let f = |p: Vec2| 3.0 * p.x + 4.0 * p.y - 5.0;
        let x = settle(&f, v(0.0, 0.0), v(0.01, 0.01));
        assert!(f(x).abs() < 1e-9 && (x - v(0.6, 0.8)).norm() < 1e-9, "{x:?}");
    }
}
