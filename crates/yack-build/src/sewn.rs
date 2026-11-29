// yack: a solid sewn from patches: Bézier and B-spline (also rational) patches on their own surfaces and flat fills of closed chains of curves, joined where their edges coincide.
//! [`sewn`]: one face per patch, welded along the edges two patches share exactly (the same
//! degree, knots, control points and weights, either way round), a side whose points all coincide being a pole of its patch
//! rather than an edge. The faces must close into one shell; the solid is then turned to point out.
//! Face `k` is `patch_<k>`.

use crate::{
    Error, Result, check,
    build::{PartFace, Parts, solid_of},
    geom::{BSpline, Curve, NurbsCurve, NurbsSurface, Plane, Surface},
    math::{Frame, Point3, Vec3},
    tol,
    topo::{Brep, FaceName},
};

/// One patch of a sewn set.
#[derive(Clone, Debug)]
pub enum Patch {
    /// A Bézier patch on the control net `ctrl`: rows along u, degree rows − 1 by columns − 1.
    Bezier { ctrl: Vec<Vec<Point3>> },
    /// A B-spline patch, rational with `weights`: degrees and knot vectors in u and v, and the
    /// net laid out as a Bézier patch's is (`ctrl[i][j]`, `i` along u).
    Bspline { degree: [u32; 2], knots: [Vec<f64>; 2], ctrl: Vec<Vec<Point3>>, weights: Option<Vec<Vec<f64>>> },
    /// The flat face filling a closed chain of curves laid end to end in one plane.
    PlanarFill { boundary: Vec<BSpline> },
    /// [`Patch::PlanarFill`] of curves that may be rational (a disc's quarter circles), each
    /// welded where another patch has the same side.
    PlanarFillCurves { boundary: Vec<FillCurve> },
    /// A fill spanning a closed chain of curves that need not be flat.
    Fill { boundary: Vec<BSpline> },
}

/// A clamped B-spline boundary curve of a flat fill, rational with `weights`.
#[derive(Clone, Debug)]
pub struct FillCurve {
    pub degree: u32,
    pub knots: Vec<f64>,
    pub ctrl: Vec<Point3>,
    pub weights: Option<Vec<f64>>,
}

fn decline<T>(why: &str) -> Result<T> {
    Err(Error::Unsupported(why.into()))
}

/// The solid `patches` close up, named under `feature`. Declines (`Unsupported`) a fill that is
/// not flat, a set that does not close into one shell, and an edge two patches share only to
/// within something larger than the tolerance (a gap it would have to close).
pub fn sewn(patches: &[Patch], feature: &str) -> Result<Brep> {
    if patches.is_empty() {
        return Err(Error::InvalidInput("a sewn solid needs patches".into()));
    }
    let mut parts = Parts { points: Vec::new(), edges: Vec::new(), faces: Vec::new() };
    // Each edge's side, to find it again when another patch shares it.
    let mut edge_ctrl: Vec<Side> = Vec::new();
    for (k, p) in patches.iter().enumerate() {
        let names = std::iter::once(FaceName::new(feature, format!("patch_{k}"))).collect();
        let face = match p {
            Patch::Bezier { ctrl } => bezier_face(ctrl, &mut parts, &mut edge_ctrl, names)?,
            Patch::Bspline { degree, knots, ctrl, weights } => bspline_face(*degree, knots, ctrl, weights.as_deref(), &mut parts, &mut edge_ctrl, names)?,
            Patch::PlanarFill { boundary } => {
                let sides = boundary.iter().map(|c| Side::bezier(c.control_points())).collect();
                planar_face(sides, &mut parts, &mut edge_ctrl, names)?
            }
            Patch::PlanarFillCurves { boundary } => {
                let d = |x: u32| usize::try_from(x).unwrap_or(usize::MAX);
                let sides = boundary.iter().map(|c| Side::new(d(c.degree), &c.knots, c.ctrl.clone(), c.weights.clone())).collect::<Result<Vec<_>>>()?;
                planar_face(sides, &mut parts, &mut edge_ctrl, names)?
            }
            Patch::Fill { .. } => return decline("a sewn solid with a fill that is not flat"),
        };
        parts.faces.push(face);
    }
    // Every edge used exactly twice, once each way: the faces close into a shell.
    let mut uses = vec![(0usize, 0usize); parts.edges.len()];
    for f in &parts.faces {
        for lp in &f.loops {
            for &(e, rev) in lp {
                if let Some(u) = uses.get_mut(e) {
                    if rev { u.1 += 1 } else { u.0 += 1 }
                }
            }
        }
    }
    if uses.iter().any(|&(a, b)| a != 1 || b != 1) {
        return decline("a sewn set that does not close into one shell");
    }
    let b = solid_of(&parts)?;
    // Turned so the faces point out.
    let b = match b.solid_ids().next() {
        Some(sid) if yack_measure::solid_volume_sign(&b, sid) < 0.0 => {
            for f in &mut parts.faces {
                f.reversed = !f.reversed;
                for lp in &mut f.loops {
                    lp.reverse();
                    for u in lp.iter_mut() {
                        u.1 = !u.1;
                    }
                }
            }
            solid_of(&parts)?
        }
        _ => b,
    };
    let issues = check::check(&b);
    if issues.is_empty() { Ok(b) } else { Err(Error::InvalidResult(issues.into_iter().map(|i| i.to_string()).collect())) }
}

/// The point index of `p`, the one already there within the tolerance or a new one.
fn point(parts: &mut Parts, p: Point3) -> usize {
    if let Some(i) = parts.points.iter().position(|q| q.dist(p) <= tol::LINEAR) {
        return i;
    }
    parts.points.push(p);
    parts.points.len() - 1
}

/// Two knots of a [0, 1] parametrisation this close are one knot, and two weights normalised to
/// the first this close are one weight.
const SAME: f64 = 1e-12; // tol: identity of dimensionless knot and weight values

/// A patch side as a curve: degree, knots on [0, 1], control points, and weights normalised so
/// the first is one (`None` when all are one).
#[derive(Clone, Debug)]
struct Side {
    degree: usize,
    knots: Vec<f64>,
    ctrl: Vec<Point3>,
    weights: Option<Vec<f64>>,
}

impl Side {
    /// The Bézier curve through `ctrl`.
    fn bezier(ctrl: &[Point3]) -> Side {
        let n = ctrl.len();
        Side { degree: n.saturating_sub(1), knots: std::iter::repeat_n(0.0, n).chain(std::iter::repeat_n(1.0, n)).collect(), ctrl: ctrl.to_vec(), weights: None }
    }

    /// The B-spline of `degree` on `knots` through `ctrl`, weighted by `weights`.
    fn new(degree: usize, knots: &[f64], ctrl: Vec<Point3>, weights: Option<Vec<f64>>) -> Result<Side> {
        let (Some(&k0), Some(&k1)) = (knots.first(), knots.last()) else { return decline("a patch side with no knots") };
        if k1 - k0 <= 0.0 {
            return decline("a patch side on an empty knot range");
        }
        let weights = match weights {
            Some(w) => {
                let w0 = w.first().copied().unwrap_or(1.0);
                if w0 <= 0.0 {
                    return decline("a patch side with a weight that is not positive");
                }
                let w: Vec<f64> = w.iter().map(|x| x / w0).collect();
                if w.iter().all(|x| (x - 1.0).abs() <= SAME) { None } else { Some(w) }
            }
            None => None,
        };
        Ok(Side { degree, knots: knots.iter().map(|&t| (t - k0) / (k1 - k0)).collect(), ctrl, weights })
    }

    /// The same curve run the other way.
    fn reversed(&self) -> Side {
        let weights = self.weights.as_ref().map(|w| {
            let last = w.last().copied().unwrap_or(1.0);
            w.iter().rev().map(|x| x / last).collect()
        });
        Side { degree: self.degree, knots: self.knots.iter().rev().map(|&t| 1.0 - t).collect(), ctrl: self.ctrl.iter().rev().copied().collect(), weights }
    }

    /// How far `o`'s control points are from this side's, when the two have the same degree,
    /// knots and weights (infinitely far otherwise).
    fn gap(&self, o: &Side) -> f64 {
        let close = |x: &[f64], y: &[f64]| x.len() == y.len() && x.iter().zip(y).all(|(a, b)| (a - b).abs() <= SAME);
        let weights = match (&self.weights, &o.weights) {
            (None, None) => true,
            (Some(a), Some(b)) => close(a, b),
            _ => false,
        };
        if self.degree != o.degree || self.ctrl.len() != o.ctrl.len() || !close(&self.knots, &o.knots) || !weights {
            return f64::INFINITY;
        }
        self.ctrl.iter().zip(&o.ctrl).map(|(p, q)| p.dist(*q)).fold(0.0f64, f64::max)
    }

    /// The side's curve: a B-spline up to the cubic (BSpline's own limit), past it, or rational,
    /// a NURBS curve.
    fn curve(&self) -> Result<Curve> {
        Ok(match &self.weights {
            None if self.degree <= 3 => Curve::BSpline(BSpline::new(self.degree, self.knots.clone(), self.ctrl.clone())?),
            w => Curve::Nurbs(Box::new(NurbsCurve::new(self.degree, self.knots.clone(), self.ctrl.clone(), w.clone())?)),
        })
    }
}

/// A use of the edge on `side`: the edge already there with the same curve either way round, or a
/// new one; `None` for a side whose points all coincide (a pole: no edge). Control points that
/// match only to within more than the tolerance but less than a hundred times it are a gap this
/// does not close, and decline.
fn edge(side: Side, parts: &mut Parts, edge_ctrl: &mut Vec<Side>) -> Result<Option<(usize, bool)>> {
    let (Some(&a), Some(&z)) = (side.ctrl.first(), side.ctrl.last()) else { return decline("a patch side with no points") };
    if side.ctrl.iter().all(|q| q.dist(a) <= tol::LINEAR) {
        return Ok(None);
    }
    let back = side.reversed();
    for (i, known) in edge_ctrl.iter().enumerate() {
        let (fwd, rev) = (known.gap(&side), known.gap(&back));
        if fwd <= tol::LINEAR {
            return Ok(Some((i, false)));
        }
        if rev <= tol::LINEAR {
            return Ok(Some((i, true)));
        }
        if fwd.min(rev) <= 100.0 * tol::LINEAR {
            return decline("two patch sides that meet only to within a gap");
        }
    }
    let curve = side.curve()?;
    let (s, e) = (point(parts, a), point(parts, z));
    parts.edges.push((curve, s, e));
    edge_ctrl.push(side);
    Ok(Some((parts.edges.len() - 1, false)))
}

/// A Bézier patch's face: its tensor surface, its loop the four sides counter-clockwise in
/// (u, v), a pole side left out.
fn bezier_face(ctrl: &[Vec<Point3>], parts: &mut Parts, edge_ctrl: &mut Vec<Side>, names: std::collections::BTreeSet<FaceName>) -> Result<PartFace> {
    let nu = ctrl.len();
    let nv = ctrl.first().map_or(0, Vec::len);
    if nu < 2 || nv < 2 || ctrl.iter().any(|r| r.len() != nv) {
        return Err(Error::InvalidInput("a Bézier patch's net must be rectangular, two rows and columns at least".into()));
    }
    let clamped = |n: usize| -> Vec<f64> { std::iter::repeat_n(0.0, n).chain(std::iter::repeat_n(1.0, n)).collect() };
    let flat: Vec<Point3> = ctrl.iter().flatten().copied().collect();
    let surface = NurbsSurface::new((nu - 1, nv - 1), (clamped(nu), clamped(nv)), (nu, nv), flat, None)?;
    let column = |j: usize| -> Vec<Point3> { ctrl.iter().filter_map(|r| r.get(j).copied()).collect() };
    let (first, last) = (ctrl.first().cloned().unwrap_or_default(), ctrl.last().cloned().unwrap_or_default());
    // v = 0 along u, u = 1 along v, v = 1 back along u, u = 0 back along v.
    let mut v1 = column(nv - 1);
    v1.reverse();
    let mut u0 = first;
    u0.reverse();
    let sides = [column(0), last, v1, u0];
    let mut lp = Vec::new();
    for side in &sides {
        if let Some(u) = edge(Side::bezier(side), parts, edge_ctrl)? {
            lp.push(u);
        }
    }
    Ok(PartFace { surface: Surface::Nurbs(Box::new(surface)), reversed: false, loops: vec![lp], names, shell: 0 })
}

/// A B-spline patch's face: its tensor surface, its loop the four sides counter-clockwise in
/// (u, v), each the boundary curve on the patch's own knots and weights, a pole side left out.
fn bspline_face(
    degree: [u32; 2],
    knots: &[Vec<f64>; 2],
    ctrl: &[Vec<Point3>],
    weights: Option<&[Vec<f64>]>,
    parts: &mut Parts,
    edge_ctrl: &mut Vec<Side>,
    names: std::collections::BTreeSet<FaceName>,
) -> Result<PartFace> {
    let nu = ctrl.len();
    let nv = ctrl.first().map_or(0, Vec::len);
    if nu < 2 || nv < 2 || ctrl.iter().any(|r| r.len() != nv) {
        return Err(Error::InvalidInput("a B-spline patch's net must be rectangular, two rows and columns at least".into()));
    }
    if let Some(w) = weights
        && (w.len() != nu || w.iter().any(|r| r.len() != nv))
    {
        return Err(Error::InvalidInput("a B-spline patch's weights must match its net".into()));
    }
    let d = |x: u32| usize::try_from(x).unwrap_or(usize::MAX);
    let (du, dv) = (d(degree[0]), d(degree[1]));
    let [ku, kv] = knots;
    let flat: Vec<Point3> = ctrl.iter().flatten().copied().collect();
    let flat_w = weights.map(|w| w.iter().flatten().copied().collect());
    let surface = NurbsSurface::new((du, dv), (ku.clone(), kv.clone()), (nu, nv), flat, flat_w)?;
    let column = |j: usize| -> Vec<Point3> { ctrl.iter().filter_map(|r| r.get(j).copied()).collect() };
    let w_column = |j: usize| -> Option<Vec<f64>> { weights.map(|w| w.iter().filter_map(|r| r.get(j).copied()).collect()) };
    let row = |i: usize| -> Vec<Point3> { ctrl.get(i).cloned().unwrap_or_default() };
    let w_row = |i: usize| -> Option<Vec<f64>> { weights.map(|w| w.get(i).cloned().unwrap_or_default()) };
    // v = 0 along u, u = 1 along v, v = 1 back along u, u = 0 back along v.
    let sides = [
        Side::new(du, ku, column(0), w_column(0))?,
        Side::new(dv, kv, row(nu - 1), w_row(nu - 1))?,
        Side::new(du, ku, column(nv - 1), w_column(nv - 1))?.reversed(),
        Side::new(dv, kv, row(0), w_row(0))?.reversed(),
    ];
    let mut lp = Vec::new();
    for side in sides {
        if let Some(u) = edge(side, parts, edge_ctrl)? {
            lp.push(u);
        }
    }
    Ok(PartFace { surface: Surface::Nurbs(Box::new(surface)), reversed: false, loops: vec![lp], names, shell: 0 })
}

/// A flat fill's face: the plane through its chain of sides, joined end to end into one loop, run
/// so that each shared edge goes the other way from its first use; declines a chain that is not
/// flat or does not close.
fn planar_face(boundary: Vec<Side>, parts: &mut Parts, edge_ctrl: &mut Vec<Side>, names: std::collections::BTreeSet<FaceName>) -> Result<PartFace> {
    let mut left = boundary;
    if left.is_empty() {
        return decline("a flat fill with no boundary");
    }
    // The chain in order, each side turned to run on from the last.
    let mut chain: Vec<Side> = vec![left.remove(0)];
    while !left.is_empty() {
        let end = chain.last().and_then(|c| c.ctrl.last().copied()).unwrap_or_default();
        let Some(i) = left.iter().position(|c| c.ctrl.first().is_some_and(|p| p.dist(end) <= tol::LINEAR) || c.ctrl.last().is_some_and(|p| p.dist(end) <= tol::LINEAR)) else {
            return decline("a flat fill whose curves do not join end to end");
        };
        let c = left.remove(i);
        chain.push(if c.ctrl.first().is_some_and(|p| p.dist(end) > tol::LINEAR) { c.reversed() } else { c });
    }
    let (Some(start), Some(end)) = (chain.first().and_then(|c| c.ctrl.first().copied()), chain.last().and_then(|c| c.ctrl.last().copied())) else {
        return decline("a flat fill with no boundary");
    };
    if start.dist(end) > tol::LINEAR {
        return decline("a flat fill whose chain does not close");
    }
    // The plane: the chain's control points' centroid and the normal of their polygon (Newell's),
    // every curve sample on it within the tolerance.
    let samples: Vec<Point3> = chain.iter().flat_map(|c| c.ctrl.iter().copied()).collect();
    let n = samples.len().max(1) as f64;
    let centre = samples.iter().fold(Vec3::new(0.0, 0.0, 0.0), |s, &p| s + p) * (1.0 / n);
    let mut normal = Vec3::new(0.0, 0.0, 0.0);
    for (p, q) in samples.iter().zip(samples.iter().cycle().skip(1)) {
        normal += (*p - centre).cross(*q - centre);
    }
    let Some(z) = normal.unit() else { return decline("a flat fill whose chain encloses no area") };
    for c in &chain {
        let curve = c.curve()?;
        let (t0, t1) = curve.domain();
        if !(0..=16).all(|k| (curve.eval(t0 + (t1 - t0) * k as f64 / 16.0) - centre).dot(z).abs() <= tol::LINEAR) {
            return decline("a flat fill whose curves do not lie in one plane");
        }
    }
    let x_hint = chain.first().and_then(|c| c.ctrl.get(1).copied()).map_or(Vec3::new(1.0, 0.0, 0.0), |p| p - centre);
    let mut lp = Vec::new();
    for c in chain {
        if let Some(u) = edge(c, parts, edge_ctrl)? {
            lp.push(u);
        }
    }
    // Run the loop the other way from its edges' other uses: those already given by patches.
    let opposed = lp.first().is_some_and(|&(e, rev)| {
        parts.faces.iter().any(|f| f.loops.iter().flatten().any(|&(e2, rev2)| e2 == e && rev2 == rev))
    });
    if opposed {
        lp.reverse();
        for u in &mut lp {
            u.1 = !u.1;
        }
    }
    // The plane's frame turned so the loop runs counter-clockwise about its normal.
    let along = if opposed { -z } else { z };
    let frame = Frame::new(centre, along, x_hint)?;
    Ok(PartFace { surface: Surface::Plane(Plane { frame }), reversed: false, loops: vec![lp], names, shell: 0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad(a: Point3, b: Point3, c: Point3, d: Point3) -> Vec<Vec<Point3>> {
        // The bilinear patch a, b along u at v = 0, d, c at v = 1.
        vec![vec![a, d], vec![b, c]]
    }

    #[test]
    fn six_flat_patches_sew_into_a_cube() {
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let (o, x, y, xy) = (p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(0.0, 2.0, 0.0), p(2.0, 2.0, 0.0));
        let up = |q: Point3| q + Vec3::new(0.0, 0.0, 2.0);
        let patches = vec![
            Patch::Bezier { ctrl: quad(o, y, xy, x) },
            Patch::Bezier { ctrl: quad(up(o), up(x), up(xy), up(y)) },
            Patch::Bezier { ctrl: quad(o, x, up(x), up(o)) },
            Patch::Bezier { ctrl: quad(x, xy, up(xy), up(x)) },
            Patch::Bezier { ctrl: quad(xy, y, up(y), up(xy)) },
            Patch::Bezier { ctrl: quad(y, o, up(o), up(y)) },
        ];
        let b = sewn(&patches, "s").unwrap();
        let v = yack_measure::volume(&b);
        assert!((v - 8.0).abs() <= 1e-9, "{v}");
        let named = b.face_ids().filter(|&f| b.face(f).names.iter().any(|n| n.face.starts_with("patch_"))).count();
        assert_eq!(named, 6);
    }

    /// A bilinear-looking net as a B-spline patch: `along_u` points along u (degree one on
    /// `ku`), two along v (a Bézier line).
    fn bs(along_u: &[Point3], up: Vec3, ku: &[f64]) -> Patch {
        let ctrl = along_u.iter().map(|&q| vec![q, q + up]).collect();
        Patch::Bspline { degree: [1, 1], knots: [ku.to_vec(), vec![0.0, 0.0, 1.0, 1.0]], ctrl, weights: None }
    }

    #[test]
    fn two_span_sides_sew_where_both_patches_have_them() {
        // The 2-cube again, every face's edges along x a two-span line (knots 0 0 ½ 1 1, its
        // middle point at x = 1): the faces through those edges are B-spline patches, the two
        // ends (x = 0, x = 2) Bézier ones. Still 8.
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let k2 = [0.0, 0.0, 0.5, 1.0, 1.0];
        let x_run = |y: f64, z: f64| [p(0.0, y, z), p(1.0, y, z), p(2.0, y, z)];
        let rev = |a: [Point3; 3]| [a[2], a[1], a[0]];
        let (ey, ez) = (Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.0, 0.0, 2.0));
        let (o, x, y, xy) = (p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(0.0, 2.0, 0.0), p(2.0, 2.0, 0.0));
        let up = |q: Point3| q + ez;
        let patches = vec![
            // bottom z = 0, normal −z: u along −x... (u, v) = (−x, +y) gives (−x) × y = −z
            bs(&rev(x_run(0.0, 0.0)), ey, &k2),
            // top z = 2: (u, v) = (+x, +y), x × y = +z
            bs(&x_run(0.0, 2.0), ey, &k2),
            // front y = 0: (u, v) = (+x, +z), x × z = −y
            bs(&x_run(0.0, 0.0), ez, &k2),
            // back y = 2: (u, v) = (−x, +z), (−x) × z = +y
            bs(&rev(x_run(2.0, 0.0)), ez, &k2),
            // the ends, Bézier: x = 2 normal +x, x = 0 normal −x
            Patch::Bezier { ctrl: quad(x, xy, up(xy), up(x)) },
            Patch::Bezier { ctrl: quad(y, o, up(o), up(y)) },
        ];
        let b = sewn(&patches, "s").unwrap();
        assert!(check::check(&b).is_empty(), "{:?}", check::check(&b));
        let v = yack_measure::volume(&b);
        assert!((v - 8.0).abs() <= 1e-9, "{v}");
    }

    /// The quarter cylinder of radius 2 and height 3 about the z axis over the first quadrant:
    /// the curved side a rational quadratic in u (weights 1, √½, 1: an exact quarter circle), the
    /// two quarter discs ruled from the axis to the arc (their axis side a pole), the two flat
    /// sides Bézier. The bottom's arc has middle weight `bottom_w`.
    fn quarter_cylinder(bottom_w: f64) -> Vec<Patch> {
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let h = Vec3::new(0.0, 0.0, 3.0);
        let arc = [p(2.0, 0.0, 0.0), p(2.0, 2.0, 0.0), p(0.0, 2.0, 0.0)];
        let w = [1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
        let wb = [1.0, bottom_w, 1.0];
        let k_arc = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let k_line = vec![0.0, 0.0, 1.0, 1.0];
        let o = p(0.0, 0.0, 0.0);
        vec![
            // curved: u along the arc, v up; (tangent) × z points out
            Patch::Bspline { degree: [2, 1], knots: [k_arc.clone(), k_line.clone()], ctrl: arc.iter().map(|&q| vec![q, q + h]).collect(), weights: Some(w.iter().map(|&x| vec![x, x]).collect()) },
            // bottom: u along the arc, v from the axis out; (tangent) × (radial) = −z
            Patch::Bspline { degree: [2, 1], knots: [k_arc.clone(), k_line.clone()], ctrl: arc.iter().map(|&q| vec![o, q]).collect(), weights: Some(wb.iter().map(|&x| vec![x, x]).collect()) },
            // top: u from the axis out, v along the arc; (radial) × (tangent) = +z
            Patch::Bspline { degree: [1, 2], knots: [k_line, k_arc], ctrl: vec![vec![o + h; 3], arc.iter().map(|&q| q + h).collect()], weights: Some(vec![w.to_vec(), w.to_vec()]) },
            // y = 0, normal −y, and x = 0, normal −x
            Patch::Bezier { ctrl: quad(o, arc[0], arc[0] + h, o + h) },
            Patch::Bezier { ctrl: quad(o, o + h, arc[2] + h, arc[2]) },
        ]
    }

    #[test]
    fn rational_patches_sew_a_quarter_cylinder() {
        // V = π·2²/4·3 = 3π.
        let b = sewn(&quarter_cylinder(std::f64::consts::FRAC_1_SQRT_2), "s").unwrap();
        assert!(check::check(&b).is_empty(), "{:?}", check::check(&b));
        let v = yack_measure::volume(&b);
        let want = 3.0 * std::f64::consts::PI;
        assert!((v - want).abs() <= 1e-9 * want, "{v} {want}");
        assert!(b.edge_ids().any(|e| matches!(b.edge(e).curve, Some(Curve::Nurbs(_)))));
    }

    #[test]
    fn a_flat_fill_of_a_rational_arc_welds_to_the_curved_side() {
        // The quarter cylinder with its top a flat fill of the arc at z = 3 (rational) and the two
        // radii back to the axis: one plane face, still 3π.
        let mut patches = quarter_cylinder(std::f64::consts::FRAC_1_SQRT_2);
        let h = 3.0;
        let p = |x: f64, y: f64| Point3::new(x, y, h);
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let line = |a: Point3, b: Point3| FillCurve { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], ctrl: vec![a, b], weights: None };
        let top = Patch::PlanarFillCurves {
            boundary: vec![
                FillCurve { degree: 2, knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], ctrl: vec![p(2.0, 0.0), p(2.0, 2.0), p(0.0, 2.0)], weights: Some(vec![1.0, w, 1.0]) },
                line(p(0.0, 2.0), p(0.0, 0.0)),
                line(p(0.0, 0.0), p(2.0, 0.0)),
            ],
        };
        patches[2] = top;
        let b = sewn(&patches, "s").unwrap();
        assert!(check::check(&b).is_empty(), "{:?}", check::check(&b));
        let v = yack_measure::volume(&b);
        let want = 3.0 * std::f64::consts::PI;
        assert!((v - want).abs() <= 1e-9 * want, "{v} {want}");
        let planes = b.face_ids().filter(|&f| matches!(b.face(f).surface, Surface::Plane(_))).count();
        assert_eq!((planes, b.face_ids().count()), (1, 5));
    }

    #[test]
    fn quintic_sides_sew_as_nurbs_curves() {
        // The 2-cube with its x-edges quintic Bézier lines (six points evenly along x, so still
        // straight): degree 5 is past BSpline's cubic limit, so those sides are NURBS curves.
        // Still 8.
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let k5 = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0];
        let run = |y: f64, z: f64| -> Vec<Point3> { (0..6).map(|i| p(0.4 * f64::from(i), y, z)).collect() };
        let rev = |mut a: Vec<Point3>| {
            a.reverse();
            a
        };
        let quint = |along_u: Vec<Point3>, up: Vec3| Patch::Bspline {
            degree: [5, 1],
            knots: [k5.to_vec(), vec![0.0, 0.0, 1.0, 1.0]],
            ctrl: along_u.iter().map(|&q| vec![q, q + up]).collect(),
            weights: None,
        };
        let (ey, ez) = (Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.0, 0.0, 2.0));
        let (o, x, y, xy) = (p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0), p(0.0, 2.0, 0.0), p(2.0, 2.0, 0.0));
        let up = |q: Point3| q + ez;
        let patches = vec![
            quint(rev(run(0.0, 0.0)), ey),
            quint(run(0.0, 2.0), ey),
            quint(run(0.0, 0.0), ez),
            quint(rev(run(2.0, 0.0)), ez),
            Patch::Bezier { ctrl: quad(x, xy, up(xy), up(x)) },
            Patch::Bezier { ctrl: quad(y, o, up(o), up(y)) },
        ];
        let b = sewn(&patches, "s").unwrap();
        assert!(check::check(&b).is_empty(), "{:?}", check::check(&b));
        let v = yack_measure::volume(&b);
        assert!((v - 8.0).abs() <= 1e-9, "{v}");
        assert!(b.edge_ids().any(|e| matches!(b.edge(e).curve, Some(Curve::Nurbs(_)))));
    }

    #[test]
    fn sides_that_differ_only_in_weights_do_not_sew() {
        // The bottom's arc weighted 1, ½, 1 (same control points, not the curved side's circle):
        // the two arc sides are different curves, so the set does not close.
        assert!(matches!(sewn(&quarter_cylinder(0.5), "s"), Err(Error::Unsupported(_))));
    }

    #[test]
    fn an_open_set_is_declined() {
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let r = sewn(&[Patch::Bezier { ctrl: quad(p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(1.0, 1.0, 0.0), p(0.0, 1.0, 0.0)) }], "s");
        assert!(matches!(r, Err(Error::Unsupported(_))), "{r:?}");
    }
}
