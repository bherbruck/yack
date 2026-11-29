// yack: which points the moving body reaches into: the deepest it holds a point along the point's path through its frame (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/trim/reach.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths and `Motion::rate` answering `Option` (a body whose motion has no frame is `None`); no indexing
//   (checked reads everywhere); the plain-search test hook and its golden-section twin dropped; `// tol:` marks; tests are new:
//   a ball slid and turned, against the closed forms of what it reaches.
//! Which points the moving body reaches into: a point lies inside the swept solid where, at some
//! `τ`, the body moved there holds it, which is read along the point's path through the body's own
//! frame, `M(τ)⁻¹·p` (the inverted trajectory of Ilies and Shapiro 1999 and Erdim and Ilies 2008),
//! as the deepest the body holds it there.

use yack_math::kernel::{Point3, Transform};
use yack_topo::Brep;

use super::section::Section;
use super::brent;
use crate::envelope::motion::{Motion, Twist};

/// The moving body, ready to say how deep it reaches each point.
pub(crate) struct Reach<'a> {
    section: Section,
    motion: &'a Motion,
    span: (f64, f64),
    taus: Vec<f64>,
    backs: Vec<Transform>,
    /// The body's pose undone at the two ends of the span.
    ends: [Transform; 2],
    /// How fast each point of the body's frame moves there, where the motion is steady.
    twist: Option<Twist>,
    /// The body's size: the diagonal of its box.
    pub size: f64,
    /// How deep a point must lie to count as reached: a hair, so a point on the swept solid's
    /// boundary, which the body touches but never holds, does not.
    pub hair: f64,
}

/// `vals[k]`, or NaN past the end (a sample that was never read).
fn at(vals: &[f64], k: usize) -> f64 {
    vals.get(k).copied().unwrap_or(f64::NAN)
}

impl<'a> Reach<'a> {
    /// The reach of `body` as `motion` carries it over `span`, where the body's depth has a closed
    /// form and the motion has a frame all along `span`; else `None`.
    pub(crate) fn new(body: &Brep, motion: &'a Motion, span: (f64, f64)) -> Option<Reach<'a>> {
        let section = Section::of(body)?;
        let bounds = yack_topo::bbox::bbox(body);
        let size = bounds.diagonal();
        // Samples close enough that the depth along a path changes little between them: a step
        // moves no point of the body more than a fiftieth of its size.
        let corners = {
            let (lo, hi) = (bounds.min, bounds.max);
            (0..8)
                .map(|k| {
                    Point3::new(
                        if k & 1 == 0 { lo.x } else { hi.x },
                        if k & 2 == 0 { lo.y } else { hi.y },
                        if k & 4 == 0 { lo.z } else { hi.z },
                    )
                })
                .collect::<Vec<_>>()
        };
        let probe = 1024;
        let poses: Vec<Transform> = (0..=probe)
            .map(|k| motion.rate(span.0 + (span.1 - span.0) * k as f64 / probe as f64).map(|r| r.0))
            .collect::<Option<_>>()?;
        let travel: f64 = poses
            .windows(2)
            .map(|w| match w {
                [a, b] => corners.iter().map(|&c| a.point(c).dist(b.point(c))).fold(0.0, f64::max),
                _ => 0.0,
            })
            .sum();
        let n = ((50.0 * travel / size.max(f64::MIN_POSITIVE)).ceil() as usize).clamp(64, 4096);
        let taus: Vec<f64> = (0..=n).map(|k| span.0 + (span.1 - span.0) * k as f64 / n as f64).collect();
        let backs: Vec<Transform> = taus
            .iter()
            .map(|&t| motion.rate(t).map(|r| r.0.inverse()))
            .collect::<Option<_>>()?;
        let ends = [motion.rate(span.0)?.0.inverse(), motion.rate(span.1)?.0.inverse()];
        Some(Reach {
            section,
            motion,
            span,
            taus,
            backs,
            ends,
            twist: motion.steady(),
            size,
            hair: 1e-10 * size.max(1.0), // tol: relative, a hair under the body's own scale
        })
    }

    fn tau(&self, k: usize) -> f64 {
        self.taus.get(k).copied().unwrap_or(self.span.1)
    }

    fn depth_at(&self, p: Point3, tau: f64) -> f64 {
        match self.motion.rate(tau) {
            Some((pose, _)) => self.section.depth(pose.inverse().point(p)),
            None => f64::NEG_INFINITY,
        }
    }

    /// The depth of `p` at sample `k`.
    fn depth_back(&self, p: Point3, k: usize) -> f64 {
        match self.backs.get(k) {
            Some(back) => self.section.depth(back.point(p)),
            None => f64::NEG_INFINITY,
        }
    }

    /// The most of the depth of `p` between the samples beside sample `k`, whose depths `vals`
    /// holds, and where: the best of a few places between them, then Brent's search for a peak
    /// (Brent 1973, ch. 5) from it. Where two peaks share the bracket (the body's own touch at an
    /// end of the motion and another just inside it), the places pick the higher.
    fn most(&self, p: Point3, k: usize, vals: &[f64]) -> (f64, f64) {
        let (i, j) = (k.saturating_sub(1), (k + 1).min(vals.len().saturating_sub(1)));
        let (a, b) = (self.tau(i), self.tau(j));
        let m = 8;
        let mut xs: Vec<f64> = (0..=m).map(|q| a + (b - a) * q as f64 / m as f64).collect();
        let middle = (i + 2 == j).then_some(m / 2);
        if let Some(q) = middle
            && let Some(x) = xs.get_mut(q)
        {
            *x = self.tau(k);
        }
        let ds: Vec<f64> = (0..=m)
            .map(|q| match q {
                0 => at(vals, i),
                q if q == m => at(vals, j),
                q if Some(q) == middle => at(vals, k),
                q => self.depth_at(p, xs.get(q).copied().unwrap_or(a)),
            })
            .collect();
        let (q, d) = ds
            .iter()
            .copied()
            .enumerate()
            .max_by(|x, y| x.1.total_cmp(&y.1))
            .unwrap_or((0, f64::NEG_INFINITY));
        let x_at = |q: usize| xs.get(q).copied().unwrap_or(a);
        let bracket = (x_at(q.saturating_sub(1)), x_at((q + 1).min(m)));
        let tol = 0.25e-9 * (self.span.1 - self.span.0); // tol: a parameter, the peak's bracket
        brent::peak(&mut |x| self.depth_at(p, x), bracket, (x_at(q), d), tol)
    }

    /// No less than the depth of `p` changes from one sample of its path to the next. The depth
    /// is a distance from the body's surface, so it changes no faster than the point moves, and
    /// under a steady motion the point's speed through the body's frame is the same all along its
    /// path. Unbounded where the motion is not steady.
    fn step(&self, p: Point3) -> f64 {
        let (Some(twist), Some(first)) = (self.twist, self.backs.first()) else {
            return f64::INFINITY;
        };
        let n = self.backs.len().saturating_sub(1) as f64;
        let speed = twist.at(first.point(p)).norm();
        speed * (self.span.1 - self.span.0).abs() / n * (1.0 + 1e-9) + 1e-12 * self.size // tol: relative, rounding of the step bound
    }

    /// The deepest the body reaches `p` over the whole motion, and where. Each sampled peak of
    /// the depth along the point's path that may reach `above` is searched for its top: a smooth
    /// peak rises above its highest sample by less than that sample's larger step to a neighbour.
    /// With `above`, the search stops at the first depth past it. A sample is read only where it
    /// could be the highest or a peak to search: between two samples `j` apart the depth is at
    /// most the mean of the two and of `j` steps' change, and a sample two steps under the highest
    /// is no such peak, nor is one a step under `above`.
    fn deepest_past(&self, p: Point3, above: Option<f64>) -> (f64, f64) {
        let n = self.backs.len().saturating_sub(1);
        let step = self.step(p);
        let past = above.unwrap_or(f64::NEG_INFINITY);
        let needed = |top: f64| (top - 2.0 * step).max(past - step);
        let mut vals = vec![f64::NAN; n + 1];
        let mut top = f64::NEG_INFINITY;
        let read = |k: usize, vals: &mut [f64], top: &mut f64| -> f64 {
            if at(vals, k).is_nan() {
                let d = self.depth_back(p, k);
                if let Some(slot) = vals.get_mut(k) {
                    *slot = d;
                }
                *top = top.max(d);
            }
            at(vals, k)
        };
        let coarse = n.clamp(1, 8);
        let marks: Vec<usize> = (0..=coarse).map(|i| n * i / coarse).collect();
        for &k in &marks {
            let d = read(k, &mut vals, &mut top);
            if d > past && above.is_some() {
                return (d, self.tau(k));
            }
        }
        let mut gaps: Vec<(usize, usize)> = marks
            .windows(2)
            .filter_map(|w| match w {
                [a, b] => Some((*a, *b)),
                _ => None,
            })
            .collect();
        while let Some((i, j)) = gaps.pop() {
            let most = 0.5 * (at(&vals, i) + at(&vals, j) + (j - i) as f64 * step);
            if j - i < 2 || most < needed(top) {
                continue;
            }
            let k = (i + j) / 2;
            let d = read(k, &mut vals, &mut top);
            if d > past && above.is_some() {
                return (d, self.tau(k));
            }
            gaps.push((i, k));
            gaps.push((k, j));
        }
        // A sample left unread lies under `needed`, so reading it beside a peak changes neither.
        let needed = needed(top);
        for k in 0..=n {
            if at(&vals, k) >= needed {
                for near in [k.saturating_sub(1), (k + 1).min(n)] {
                    read(near, &mut vals, &mut top);
                }
            }
        }
        let mut best = (0..=n)
            .filter(|&k| !at(&vals, k).is_nan())
            .map(|k| (at(&vals, k), self.tau(k)))
            .fold((f64::NEG_INFINITY, 0.0), |x, y| if y.0 > x.0 { y } else { x });
        let floor = above.unwrap_or(best.0);
        for k in 0..=n {
            let here = at(&vals, k);
            if here.is_nan() || here < needed {
                continue;
            }
            let left = if k == 0 { 0.0 } else { here - at(&vals, k - 1) };
            let right = if k == n { 0.0 } else { here - at(&vals, k + 1) };
            if left < 0.0 || right < 0.0 || here + 2.0 * left.max(right) < floor.min(best.0) {
                continue;
            }
            let found = self.most(p, k, &vals);
            if found.0 > best.0 {
                best = found;
            }
            if above.is_some_and(|a| best.0 > a) {
                return best;
            }
        }
        best
    }

    /// The deepest the body reaches `p` over the whole motion.
    pub(crate) fn deepest(&self, p: Point3) -> f64 {
        self.deepest_past(p, None).0
    }

    /// Where along the motion the body reaches `p` deepest.
    pub(crate) fn deepest_place(&self, p: Point3) -> f64 {
        self.deepest_past(p, None).1
    }

    /// How deep the body lies at `p` where the motion starts (`end` false) or stops.
    pub(crate) fn depth_at_end(&self, p: Point3, end: bool) -> f64 {
        match self.ends.get(usize::from(end)) {
            Some(back) => self.section.depth(back.point(p)),
            None => f64::NEG_INFINITY,
        }
    }

    /// The motion's span of `τ`.
    pub(crate) fn span(&self) -> (f64, f64) {
        self.span
    }

    /// Whether the body reaches into `p`: whether `p` lies inside the swept solid.
    pub(crate) fn holds(&self, p: Point3) -> bool {
        self.deepest_past(p, Some(self.hair)).0 > self.hair
    }
}

#[cfg(test)]
mod tests {
    use yack_build::primitive;
    use yack_math::kernel::{Frame, Vec3};

    use super::*;

    /// A ball of radius 1 at the origin, slid 4 along x: the swept solid is a capsule, so a point's
    /// reach is `1 - (its distance to the segment from (0,0,0) to (4,0,0))`.
    #[test]
    fn a_ball_slid_reaches_the_capsule_round_its_path() {
        let ball = primitive::sphere(&Frame::WORLD, 1.0, "b").unwrap();
        let motion = Motion::Slide(Vec3::new(4.0, 0.0, 0.0));
        let reach = Reach::new(&ball, &motion, (0.0, 1.0)).unwrap();
        let near = |p: Vec3| {
            let t = (p.x / 4.0).clamp(0.0, 1.0);
            (p - Vec3::new(4.0 * t, 0.0, 0.0)).norm()
        };
        for p in [
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 0.5, 0.0),
            Vec3::new(-0.5, 0.0, 0.3),
            Vec3::new(4.2, 0.1, 0.0),
            Vec3::new(2.0, 1.5, 0.0),
            Vec3::new(5.5, 0.0, 0.0),
        ] {
            assert!((reach.deepest(p) - (1.0 - near(p))).abs() < 1e-7, "{p:?}: {}", reach.deepest(p));
            assert_eq!(reach.holds(p), near(p) < 1.0 - reach.hair - 1e-9, "{p:?}");
        }
        // The reach's end poses: the ball where it starts and where it stops.
        assert!((reach.depth_at_end(Vec3::new(0.2, 0.0, 0.0), false) - 0.8).abs() < 1e-9);
        assert!((reach.depth_at_end(Vec3::new(4.2, 0.0, 0.0), true) - 0.8).abs() < 1e-9);
        assert_eq!(reach.span(), (0.0, 1.0));
    }

    /// A ball of radius 1 at (3,0,0) turned a quarter turn about z: its centre sweeps a quarter circle of radius 3.
    #[test]
    fn a_ball_turned_reaches_the_tube_round_its_arc() {
        let ball = primitive::sphere(&Frame::WORLD.translated(Vec3::new(3.0, 0.0, 0.0)), 1.0, "b").unwrap();
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: std::f64::consts::FRAC_PI_2 };
        let reach = Reach::new(&ball, &motion, (0.0, 1.0)).unwrap();
        // Distance from the quarter arc: the radial gap on the arc's angles, the end points beyond them.
        let arc = |p: Vec3| {
            let ang = p.y.atan2(p.x);
            if (0.0..=std::f64::consts::FRAC_PI_2).contains(&ang) {
                (p.x.hypot(p.y) - 3.0).hypot(p.z)
            } else {
                (p - Vec3::new(3.0, 0.0, 0.0)).norm().min((p - Vec3::new(0.0, 3.0, 0.0)).norm())
            }
        };
        for p in [Vec3::new(3.0, 0.0, 0.0), Vec3::new(2.5, 2.5, 0.0), Vec3::new(0.0, 3.4, 0.2), Vec3::new(2.0, 2.0, 0.9), Vec3::new(0.0, 0.0, 0.0), Vec3::new(3.0, -0.8, 0.0)] {
            assert!((reach.deepest(p) - (1.0 - arc(p))).abs() < 1e-6, "{p:?}: {} vs {}", reach.deepest(p), 1.0 - arc(p));
        }
    }

    #[test]
    fn a_body_that_is_not_a_body_of_revolution_has_no_reach() {
        let b = primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "b").unwrap();
        assert!(Reach::new(&b, &Motion::Slide(Vec3::new(1.0, 0.0, 0.0)), (0.0, 1.0)).is_none());
    }
}
