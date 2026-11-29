// yack: characteristic curves of a face in closed form where its rate has one.
// Adapted from springrep@f2ad60e src/sweep/solid/contour.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: written onto yack's kernel types: checked access in place of indexing, small helpers named,
// the root finder shared by `whole_lines` as one function; tests are new and check each form against
// the zero set of the rate worked out by hand.
//! Characteristic curves in closed form. On the surfaces a rigid velocity `ω × p + v` meets in a
//! simple way, the rate `g = n·V` is simple in one parameter: affine in both on a plane; affine in
//! `v` on a cylinder, cone or extrusion, whose normal is the same all along `v`; and
//! `a(u)·cos v + b(u)·sin v` on a sphere or torus. Each solution for the other parameter is a branch
//! of the characteristic set over the whole surface, whose points are exact; a branch is clipped to
//! a face by the face's winding number along it, and its runs inside the face are the face's
//! characteristic curves.

use std::f64::consts::{FRAC_PI_2, PI};

use yack_geom::Surface;
use yack_math::kernel::{Point3, Vec2};
use yack_topo::domain::Domain;

use super::grazing::Rate;

/// How the rate varies over a surface whose characteristic set has a closed form.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Form {
    /// Affine in `(u, v)`: a plane.
    Affine,
    /// `n(u) + v·d(u)`: a cylinder, a cone or an extrusion.
    Linear,
    /// `a(u)·cos v + b(u)·sin v`: a sphere or a torus.
    Harmonic,
}

pub(crate) fn form(s: &Surface) -> Option<Form> {
    match s {
        Surface::Plane(_) => Some(Form::Affine),
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Extrusion(_) => Some(Form::Linear),
        Surface::Sphere(_) | Surface::Torus(_) => Some(Form::Harmonic),
        _ => None,
    }
}

/// A branch of the characteristic set as a map from its own parameter to surface parameters.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Branch {
    /// `v = −n(u)/d(u)` on a [`Form::Linear`] surface.
    Ratio,
    /// The solution of `a cos v + b sin v = 0` at the angle `atan2(b, a) + shift`, on a
    /// [`Form::Harmonic`] surface, taken into the face's window of `v`.
    Angle { shift: f64 },
    /// The line `u = at`, all of whose points the rate vanishes on.
    AtU { at: f64 },
    /// The line `origin + s·dir` in the parameter plane, on a plane.
    Line { origin: Vec2, dir: Vec2 },
}

/// A run of a branch inside a face, from parameter `s.0` to `s.1`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Run {
    pub branch: Branch,
    pub s: (f64, f64),
}

/// The closed form of one face's rate: its window and coefficients.
pub(crate) struct Closed<'a> {
    pub rate: &'a Rate<'a>,
    pub form: Form,
    pub lo: Vec2,
    pub hi: Vec2,
}

/// Samples of a coefficient over the window's `u` when looking for where it vanishes.
const ROOT_SAMPLES: usize = 720;
/// Samples of the window's `u` when taking the size of a coefficient.
const SIZE_SAMPLES: usize = 360;
/// Samples of a branch's parameter when clipping it to a face.
const RUN_SAMPLES: usize = 720;
/// Halvings that pin a sign change, or a run's end.
const HALVINGS: usize = 80;
/// How many times each side of a mark a run is looked for, nearer by halves each time.
const MARK_SIDES: i32 = 40;

impl Closed<'_> {
    /// `(n, d)` of a linear form at `u`, from the rate at the window's two ends in `v`.
    fn linear(&self, u: f64) -> (f64, f64) {
        let (v0, v1) = (self.lo.y, self.hi.y.max(self.lo.y + 1.0));
        let (g0, g1) = (self.rate.at(Vec2::new(u, v0)), self.rate.at(Vec2::new(u, v1)));
        let d = (g1 - g0) / (v1 - v0);
        (g0 - v0 * d, d)
    }

    /// `(a, b)` of a harmonic form at `u`.
    fn harmonic(&self, u: f64) -> (f64, f64) {
        (self.rate.at(Vec2::new(u, 0.0)), self.rate.at(Vec2::new(u, FRAC_PI_2)))
    }

    /// Where `b` puts its point at `s`, in surface parameters: `None` where it has none.
    pub(crate) fn uv(&self, b: Branch, s: f64) -> Option<Vec2> {
        match b {
            Branch::Ratio => {
                let (n, d) = self.linear(s);
                let v = -n / d;
                v.is_finite().then(|| Vec2::new(s, v))
            }
            Branch::Angle { shift } => {
                let (a, bb) = self.harmonic(s);
                if a == 0.0 && bb == 0.0 {
                    return None;
                }
                Some(Vec2::new(s, self.in_window_v(bb.atan2(a) + shift)))
            }
            Branch::AtU { at } => Some(Vec2::new(at, s)),
            Branch::Line { origin, dir } => Some(origin + dir * s),
        }
    }

    /// `v` moved by whole periods into the face's window, where `v` is periodic.
    fn in_window_v(&self, v: f64) -> f64 {
        match self.rate.surface.v_period() {
            Some(p) => v - ((v - self.lo.y) / p).floor() * p,
            None => {
                // A sphere's latitude: the solution a half turn away is the same point's other
                // reading, outside the range.
                let mut v = v;
                while v > FRAC_PI_2 + 1e-12 { // tol: rounding slack on the pole's latitude
                    v -= PI;
                }
                while v < -FRAC_PI_2 - 1e-12 { // tol: rounding slack on the pole's latitude
                    v += PI;
                }
                v
            }
        }
    }

    /// The branches over the face's window, each with the range of its own parameter.
    pub(crate) fn branches(&self, eps: f64) -> Vec<(Branch, (f64, f64))> {
        let (lo, hi) = (self.lo, self.hi);
        let mut out = Vec::new();
        match self.form {
            Form::Affine => {
                let c = self.rate.at(lo);
                let gu = self.rate.at(Vec2::new(hi.x, lo.y)) - c;
                let gv = self.rate.at(Vec2::new(lo.x, hi.y)) - c;
                let (du, dv) = (hi.x - lo.x, hi.y - lo.y);
                // g = c + gu·(u − lo.u)/du + gv·(v − lo.v)/dv.
                let grad = Vec2::new(gu / du, gv / dv);
                let g2 = grad.dot(grad);
                if g2.sqrt() * (du + dv) <= eps {
                    return out;
                }
                let origin = lo - grad * (c / g2);
                let dir = Vec2::new(-grad.y, grad.x) / g2.sqrt();
                // The line's stretch across the window, padded.
                let reach = (hi - lo).norm();
                let s_mid = ((lo + hi) * 0.5 - origin).dot(dir);
                out.push((Branch::Line { origin, dir }, (s_mid - reach, s_mid + reach)));
            }
            Form::Linear => {
                // Where the rate does not change along `v` it vanishes on whole lines.
                let d_max = self.largest(|u| self.linear(u).1);
                if d_max * (hi.y - lo.y) > eps {
                    out.push((Branch::Ratio, (lo.x, hi.x)));
                }
                for u in self.whole_lines(eps, d_max <= eps, |u| self.linear(u)) {
                    out.push((Branch::AtU { at: u }, (lo.y, hi.y)));
                }
            }
            Form::Harmonic => {
                let periodic = self.rate.surface.v_period().is_some();
                let b_max = self.largest(|u| self.harmonic(u).1);
                // On a sphere the two solutions are one point's two readings, and with no `b` the
                // rate vanishes on whole meridians; on a torus the two are the outer and inner
                // curves.
                let shifts: &[f64] = if periodic {
                    &[FRAC_PI_2, -FRAC_PI_2]
                } else if b_max > eps {
                    &[FRAC_PI_2]
                } else {
                    &[]
                };
                for &shift in shifts {
                    out.push((Branch::Angle { shift }, (lo.x, hi.x)));
                }
                for u in self.whole_lines(eps, b_max <= eps, |u| self.harmonic(u)) {
                    out.push((Branch::AtU { at: u }, (lo.y, hi.y)));
                }
            }
        }
        out
    }

    /// The largest magnitude of `f` over the window's `u`, sampled.
    fn largest(&self, f: impl Fn(f64) -> f64) -> f64 {
        let n = SIZE_SAMPLES;
        (0..=n).map(|k| f(self.lo.x + (self.hi.x - self.lo.x) * k as f64 / n as f64).abs()).fold(0.0, f64::max)
    }

    /// The values of `u` in the window where both coefficients vanish, so the rate does all along
    /// the line `u = const`: the roots of either coefficient at which the other is zero too, since
    /// one may only touch zero there, or, where the second vanishes everywhere (`flat`), the roots
    /// of the first.
    fn whole_lines(&self, eps: f64, flat: bool, coef: impl Fn(f64) -> (f64, f64)) -> Vec<f64> {
        let mut found = sign_changes(self.lo.x, self.hi.x, &|u| coef(u).0);
        if !flat {
            found.extend(sign_changes(self.lo.x, self.hi.x, &|u| coef(u).1));
        }
        found.sort_by(f64::total_cmp);
        let mut out: Vec<f64> = Vec::new();
        for u in found {
            let (a, b) = coef(u);
            let zero = a.abs() <= eps && (flat || b.abs() <= eps);
            if zero && out.last().is_none_or(|&w| (u - w).abs() > 1e-9) { // tol: roots this close are one
                out.push(u);
            }
        }
        out
    }

    /// The runs of `branch` over `range` inside the face: each stretch between where it crosses
    /// the face's boundary, the window's edge in a periodic parameter, or an end of the branch.
    /// `marks` are the branch's parameters at the roots it passes through on the boundary: a run
    /// from one is found however short it is, as where the branch runs nearly along `v`.
    pub(crate) fn runs(&self, dom: &Domain, branch: Branch, range: (f64, f64), marks: &[f64]) -> Vec<Run> {
        let n = RUN_SAMPLES;
        let mut stops: Vec<f64> = (0..=n).map(|k| range.0 + (range.1 - range.0) * k as f64 / n as f64).collect();
        stops.extend(marks.iter().filter(|&&s| s > range.0 && s < range.1));
        stops.sort_by(f64::total_cmp);
        // The branch is inside the face on one side of a mark: samples close in on it from both.
        let mut samples = stops.clone();
        for w in stops.windows(2) {
            if let &[a, b] = w {
                for (mark, other) in [(a, b), (b, a)] {
                    if marks.contains(&mark) {
                        samples.extend((1..=MARK_SIDES).map(|k| mark + (other - mark) * 0.5f64.powi(k)));
                    }
                }
            }
        }
        samples.sort_by(f64::total_cmp);
        samples.dedup();
        // A branch running along the boundary, as one on an edge the rate vanishes all along, is
        // no curve across the face.
        let inside = |s: f64| -> bool {
            self.uv(branch, s).is_some_and(|uv| {
                self.in_window(uv)
                    && dom.winding(uv) != 0
                    && !dom.on_boundary(self.rate.surface.eval(uv.x, uv.y))
            })
        };
        // Two neighbouring samples belong to one run only where the branch has no jump between
        // them: a periodic parameter carried round to the window's other edge.
        let joined = |s0: f64, s1: f64| -> bool {
            match (self.uv(branch, s0), self.uv(branch, s1)) {
                (Some(a), Some(b)) => {
                    self.rate.surface.v_period().is_none_or(|p| (a.y - b.y).abs() < 0.25 * p)
                }
                _ => false,
            }
        };
        let edge = |a: f64, b: f64, a_in: bool| -> f64 {
            // The last parameter from `a` toward `b` that keeps `a`'s side.
            let (mut x, mut y) = (a, b);
            for _ in 0..HALVINGS {
                let m = 0.5 * (x + y);
                if inside(m) == a_in && joined(x, m) {
                    x = m;
                } else {
                    y = m;
                }
            }
            if a_in { x } else { y }
        };
        let mut out = Vec::new();
        let mut start: Option<f64> = samples.first().copied().filter(|&s| inside(s));
        for w in samples.windows(2) {
            let &[s0, s1] = w else { continue };
            let (i0, i1) = (inside(s0), inside(s1));
            let joins = joined(s0, s1);
            if i0 && (!i1 || !joins) {
                let end = edge(s0, s1, true);
                if let Some(s) = start.take() {
                    out.push(Run { branch, s: (s, end) });
                }
            }
            if i1 && (!i0 || !joins) {
                start = Some(edge(s1, s0, true));
            }
        }
        if let Some(s) = start {
            out.push(Run { branch, s: (s, range.1) });
        }
        out.retain(|r| r.s.1 > r.s.0);
        out
    }

    fn in_window(&self, uv: Vec2) -> bool {
        let pad = 1e-9 * (1.0 + (self.hi - self.lo).norm()); // tol: a hair of slack on the window's edge
        uv.x >= self.lo.x - pad && uv.x <= self.hi.x + pad && uv.y >= self.lo.y - pad && uv.y <= self.hi.y + pad
    }

    pub(crate) fn point(&self, b: Branch, s: f64) -> Option<(Point3, Vec2)> {
        let uv = self.uv(b, s)?;
        Some((self.rate.surface.eval(uv.x, uv.y), uv))
    }

    /// Where branch `b`, coming from the side of `u = at` that `side` gives the sign of, meets the
    /// whole line `u = at`, on which both coefficients vanish: there the branch's own reading is
    /// `0/0`, and it is the limit of the coefficients' ratio, their derivatives' ratio.
    pub(crate) fn crossing(&self, b: Branch, at: f64, side: f64) -> Option<(Point3, Vec2)> {
        let h = 1e-6 * (self.hi.x - self.lo.x).max(1e-9); // tol: a millionth of the window, a derivative's step
        let rate = |f: &dyn Fn(f64) -> (f64, f64)| {
            let (p, m) = (f(at + h), f(at - h));
            ((p.0 - m.0) / (2.0 * h), (p.1 - m.1) / (2.0 * h))
        };
        let v = match b {
            Branch::Ratio => {
                let (dn, dd) = rate(&|u| self.linear(u));
                -dn / dd
            }
            Branch::Angle { shift } => {
                let (da, db) = rate(&|u| self.harmonic(u));
                self.in_window_v((side * db).atan2(side * da) + shift)
            }
            _ => return None,
        };
        v.is_finite().then(|| {
            let uv = Vec2::new(at, v);
            (self.rate.surface.eval(uv.x, uv.y), uv)
        })
    }

    /// The parameter of `b` at surface parameters `uv`, which lie on it.
    pub(crate) fn param_of(&self, b: Branch, uv: Vec2) -> f64 {
        match b {
            Branch::Ratio | Branch::Angle { .. } => uv.x,
            Branch::AtU { .. } => uv.y,
            Branch::Line { origin, dir } => (uv - origin).dot(dir),
        }
    }
}

/// The roots of `f` over `[lo, hi]`, sampled: where it is exactly zero at a sample, and where it
/// changes sign between two samples, pinned by halving.
fn sign_changes(lo: f64, hi: f64, f: &dyn Fn(f64) -> f64) -> Vec<f64> {
    let n = ROOT_SAMPLES;
    let at = |k: usize| lo + (hi - lo) * k as f64 / n as f64;
    let mut out = Vec::new();
    let mut prev = f(at(0));
    if prev == 0.0 {
        out.push(lo);
    }
    for k in 1..=n {
        let cur = f(at(k));
        if cur == 0.0 {
            out.push(at(k));
        } else if prev != 0.0 && cur.signum() != prev.signum() {
            let (mut a, mut b) = (at(k - 1), at(k));
            for _ in 0..HALVINGS {
                let m = 0.5 * (a + b);
                if f(m).signum() == prev.signum() {
                    a = m;
                } else {
                    b = m;
                }
            }
            out.push(0.5 * (a + b));
        }
        prev = cur;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;
    use yack_geom::{Cylinder, Plane, Sphere};
    use yack_math::kernel::{Frame, Vec3};

    /// The branches' u-lines, sorted.
    fn lines(branches: &[(Branch, (f64, f64))]) -> Vec<f64> {
        let mut at: Vec<f64> =
            branches.iter().filter_map(|(b, _)| if let Branch::AtU { at } = b { Some(*at) } else { None }).collect();
        at.sort_by(f64::total_cmp);
        at
    }

    #[test]
    fn a_plane_turned_about_an_axis_in_it_grazes_along_a_line() {
        // The plane z = 0, normal +z, under ω = (1, 0, 0), v = (0, 0, 3): the rate z·(ω × p + v) is
        // y + 3, zero along the line y = −3 (parameters u = x, v = y on the world plane).
        let surface = Surface::Plane(Plane { frame: Frame::WORLD });
        let field = |p: Point3| Vec3::X.cross(p) + Vec3::new(0.0, 0.0, 3.0);
        let rate = Rate { surface: &surface, out: 1.0, field: &field, size: 10.0 };
        let closed = Closed { rate: &rate, form: Form::Affine, lo: Vec2::new(-5.0, -8.0), hi: Vec2::new(5.0, 2.0) };
        let found = closed.branches(1e-9);
        let [(branch, range)] = found.as_slice() else { panic!("{} branches", found.len()) };
        assert!(matches!(branch, Branch::Line { .. }));
        for k in 0..=10 {
            let s = range.0 + (range.1 - range.0) * k as f64 / 10.0;
            let uv = closed.uv(*branch, s).unwrap();
            assert!((uv.y + 3.0).abs() < 1e-12, "{uv:?}");
        }
    }

    #[test]
    fn a_cylinder_slid_across_its_axis_grazes_on_two_generators() {
        // Radius 2 about z slid along x: the rate cos u vanishes at u = π/2 and 3π/2, all along v.
        let surface = Surface::Cylinder(Cylinder { frame: Frame::WORLD, radius: 2.0 });
        let field = |_: Point3| Vec3::X;
        let rate = Rate { surface: &surface, out: 1.0, field: &field, size: 5.0 };
        let closed = Closed { rate: &rate, form: Form::Linear, lo: Vec2::new(0.0, 0.0), hi: Vec2::new(TAU, 5.0) };
        let found = closed.branches(1e-9);
        let at = lines(&found);
        assert_eq!(found.len(), 2, "{found:?}");
        let [a, b] = at.as_slice() else { panic!("{at:?}") };
        assert!((a - FRAC_PI_2).abs() < 1e-12 && (b - 3.0 * FRAC_PI_2).abs() < 1e-12, "{at:?}");
    }

    #[test]
    fn a_ball_slid_grazes_on_the_meridians_square_to_the_slide() {
        // The same two meridians of a sphere (longitudes π/2 and 3π/2): one great circle round the
        // slide.
        let surface = Surface::Sphere(Sphere { frame: Frame::WORLD, radius: 1.5 });
        let field = |_: Point3| Vec3::X;
        let rate = Rate { surface: &surface, out: 1.0, field: &field, size: 3.0 };
        let closed =
            Closed { rate: &rate, form: Form::Harmonic, lo: Vec2::new(0.0, -FRAC_PI_2), hi: Vec2::new(TAU, FRAC_PI_2) };
        let at = lines(&closed.branches(1e-9));
        assert_eq!(at.len(), 2, "{at:?}");
        let [a, b] = at.as_slice() else { panic!("{at:?}") };
        assert!((a - FRAC_PI_2).abs() < 1e-12 && (b - 3.0 * FRAC_PI_2).abs() < 1e-12, "{at:?}");
    }

    #[test]
    fn a_ball_slid_aslant_grazes_on_the_great_circle_square_to_the_slide() {
        // Slide along (1, 1, 0): the rate is (cos u + sin u)·cos v, zero where cos v = 0 (the poles)
        // and where u = 3π/4 or 7π/4; the harmonic branch has b = 0 so only the lines remain.
        let surface = Surface::Sphere(Sphere { frame: Frame::WORLD, radius: 1.0 });
        let field = |_: Point3| Vec3::new(1.0, 1.0, 0.0);
        let rate = Rate { surface: &surface, out: 1.0, field: &field, size: 2.0 };
        let closed =
            Closed { rate: &rate, form: Form::Harmonic, lo: Vec2::new(0.0, -FRAC_PI_2), hi: Vec2::new(TAU, FRAC_PI_2) };
        let at = lines(&closed.branches(1e-9));
        assert_eq!(at.len(), 2, "{at:?}");
        let [a, b] = at.as_slice() else { panic!("{at:?}") };
        assert!((a - 0.75 * PI).abs() < 1e-12 && (b - 1.75 * PI).abs() < 1e-12, "{at:?}");
    }

    #[test]
    fn a_generator_of_a_cylinder_is_one_run_across_its_face() {
        // The side of the cylinder of radius 2 and height 5, slid along x: the generator at u = π/2
        // is one run from the bottom circle to the top, and the other at 3π/2 too.
        let b = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 5.0, "c").unwrap();
        let side = b.face_ids().find(|&f| matches!(b.face(f).surface, Surface::Cylinder(_))).unwrap();
        let face = b.face(side);
        let dom = yack_topo::face_domain(&b, side);
        let field = |_: Point3| Vec3::X;
        let out = if face.reversed { -1.0 } else { 1.0 };
        let rate = Rate { surface: &face.surface, out, field: &field, size: 5.0 };
        let closed = Closed { rate: &rate, form: Form::Linear, lo: Vec2::new(0.0, 0.0), hi: Vec2::new(TAU, 5.0) };
        let mut count = 0;
        for (branch, range) in closed.branches(1e-9) {
            let runs = closed.runs(&dom, branch, range, &[]);
            let [run] = runs.as_slice() else { panic!("{} runs", runs.len()) };
            assert!(run.s.0.abs() < 1e-6 && (run.s.1 - 5.0).abs() < 1e-6, "{run:?}");
            let (p, _) = closed.point(run.branch, 2.5).unwrap();
            assert!(p.x.abs() < 1e-9 && (p.y.abs() - 2.0).abs() < 1e-9 && (p.z - 2.5).abs() < 1e-9, "{p:?}");
            count += 1;
        }
        assert_eq!(count, 2);
    }

    #[test]
    fn a_ratio_branch_is_the_zero_of_an_affine_rate_along_v() {
        // A cylinder turned about the x axis through (0, 0, 0): V = ω × p, ω = (1, 0, 0): V·n for the
        // outward radial normal (cos u, sin u, 0) at (2 cos u, 2 sin u, v) is ω×p = (0, −v, 2 sin u),
        // dotted with n: −v sin u. Zero on v = 0 (the Ratio branch, n(u) = 0) and at sin u = 0.
        let surface = Surface::Cylinder(Cylinder { frame: Frame::WORLD, radius: 2.0 });
        let field = |p: Point3| Vec3::X.cross(p);
        let rate = Rate { surface: &surface, out: 1.0, field: &field, size: 5.0 };
        let closed = Closed { rate: &rate, form: Form::Linear, lo: Vec2::new(0.0, -2.0), hi: Vec2::new(TAU, 3.0) };
        let found = closed.branches(1e-9);
        let ratio = found.iter().find(|(b, _)| matches!(b, Branch::Ratio)).expect("a ratio branch");
        // Away from sin u = 0, where the rate vanishes in v too and the ratio reads 0/0.
        for k in 0..10 {
            let u = ratio.1.0 + (ratio.1.1 - ratio.1.0) * (k as f64 + 0.5) / 10.0;
            let uv = closed.uv(Branch::Ratio, u).unwrap();
            assert!(uv.y.abs() < 1e-9, "{uv:?}");
        }
    }
}
