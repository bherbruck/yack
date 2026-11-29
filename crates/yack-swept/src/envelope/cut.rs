// yack: the body cut along its characteristic curves into the pieces the motion carries outward and the rest.
// Adapted from springrep@f2ad60e src/sweep/solid/cut.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: written onto yack's kernel types and `yack_boolean::pieces`: checked access in place of
// indexing and `expect`, BTreeMap in place of HashMap, per-face work gathered in one struct, the
// helpers split by what they find; arrange's contact argument is not carried (nothing here makes a
// contact); tests are new and check the pieces of a cylinder slid across its axis by closed forms.
//! The body cut along its characteristic curves into the pieces of face the motion carries outward
//! and the rest.

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use yack_base::kernel::{Error, Result};
use yack_boolean::pieces::{PieceGeom, split_face, split_poles};
use yack_geom::{Curve, Line, Surface};
use yack_intersect::csi;
use yack_math::kernel::{Point3, Vec2, Vec3};
use yack_tol as tol;
use yack_topo::bbox::bbox;
use yack_topo::domain::{Domain, Trim, UvMap, Where};
use yack_topo::{Brep, CoedgeId, EdgeId, FaceId, FaceName, coedge_params, coedge_trim_with, face_domain};

use super::contour::{self, Branch, Closed, Run};
use super::grazing::{self, Arrival, Rate};

/// A piece of one of the body's faces, on one side of its characteristic curves.
pub(crate) struct Part {
    pub surface: Surface,
    pub reversed: bool,
    pub names: BTreeSet<FaceName>,
    pub loops: Vec<Vec<Trim>>,
    /// Whether the motion carries it outward.
    pub front: bool,
    /// The place among the body's faces of the face it is cut from.
    pub face: usize,
}

/// The body cut along its characteristic curves: its vertices (the body's own first), its edge
/// pieces, and its face pieces, whose trims name the pieces.
pub(crate) struct Cut {
    pub pool: Vec<Point3>,
    pub pieces: Vec<PieceGeom>,
    /// The range of the whole curve each piece was cut from: its edge's, or its own. The faces that
    /// pieces of one curve sweep lie on the one surface that curve sweeps.
    pub whole: Vec<(f64, f64)>,
    pub parts: Vec<Part>,
    /// The pieces of each edge, in order along it.
    pub edges: BTreeMap<EdgeId, Vec<usize>>,
    /// The pieces of characteristic curve across each face, by the face's place among the body's.
    pub curves: Vec<Vec<usize>>,
}

/// Samples along each coedge where the rate is looked for roots.
const SAMPLES: usize = 64;
/// Bisections that pin a root along a coedge.
const BISECTIONS: usize = 80;
/// Golden-section steps that pin a touch of an edge with a line, or a run's end at a pole.
const GOLDEN_STEPS: usize = 100;
/// Samples of an edge when looking for where it touches the held line.
const LINE_SAMPLES: usize = 256;

/// Where a characteristic curve meets the boundary: a point on a coedge, at its edge's parameter. A
/// seam's two coedges are two places on the face's boundary, a period apart.
#[derive(Clone, Copy, Debug)]
struct Meet {
    coedge: CoedgeId,
    t: f64,
}

/// The rate's sign at a sample, or 0 where it is within `eps` of zero.
fn sign(g: f64, eps: f64) -> i8 {
    if g > eps {
        1
    } else if g < -eps {
        -1
    } else {
        0
    }
}

/// One sample of a loop: its coedge, the edge parameter, the parameters on the face, the rate.
type Sample = (CoedgeId, f64, Vec2, f64);

/// The roots of the rate along the loops of face `f`: where its sign changes along the boundary,
/// pinned by bisection, or a single sample where it is zero between opposite signs.
fn boundary_roots(b: &Brep, f: FaceId, rate: &Rate, eps: f64) -> Vec<Meet> {
    let mut out = Vec::new();
    for &lp in &b.face(f).loops {
        // A pole is one point with one rate, whatever its row of parameters reads, and a normal
        // there taken from a parameter a hair along can come from past the pole, turned over: the
        // rate is not read at poles.
        let poles: Vec<_> =
            b.lp(lp).coedges.iter().map(|&c| b.edge(b.coedge(c).edge)).filter(|e| e.curve.is_none()).map(|e| e.start).collect();
        // The loop's samples in order: each coedge's, without its last, which is the next one's first.
        let mut samples: Vec<Sample> = Vec::new();
        for &c in &b.lp(lp).coedges {
            let e = b.edge(b.coedge(c).edge);
            let Some(curve) = e.curve.as_ref() else { continue };
            let n = SAMPLES * (curve.breakpoints(e.range.0, e.range.1).len() + 1);
            let ts = coedge_params(b, c, n);
            let uvs = b.coedge_uvs(c, &ts);
            let from_pole = poles.contains(&b.coedge_start(c));
            for (&t, &uv) in ts.iter().zip(&uvs).take(n).skip(usize::from(from_pole)) {
                samples.push((c, t, uv, rate.at(uv)));
            }
        }
        let n = samples.len();
        let signs: Vec<i8> = samples.iter().map(|s| sign(s.3, eps)).collect();
        if signs.iter().all(|&s| s == 0) {
            continue;
        }
        for i in 0..n {
            let j = (i + 1) % n;
            let (Some(a), Some(z)) = (samples.get(i), samples.get(j)) else { continue };
            let (Some(&si), Some(&sj)) = (signs.get(i), signs.get(j)) else { continue };
            // The stretch from one sample to the next lies on the first one's coedge, which ends
            // where the next coedge starts.
            if si != 0 && sj != 0 && si != sj {
                let to = if a.0 == z.0 {
                    (z.1, z.2)
                } else {
                    let end = end_param(b, a.0);
                    (end, b.coedge_uvs(a.0, &[a.1, end]).get(1).copied().unwrap_or(z.2))
                };
                out.push(Meet { coedge: a.0, t: bisect_on(b, a.0, rate, (a.1, a.2, a.3), to) });
            }
            // A lone zero between opposite signs.
            if si == 0 {
                let before = signs.get((i + n - 1) % n).copied().unwrap_or(0);
                if before != 0 && sj != 0 && before != sj {
                    out.push(Meet { coedge: a.0, t: a.1 });
                }
            }
        }
    }
    out
}

/// The parameter a coedge starts at.
fn start_param(b: &Brep, c: CoedgeId) -> f64 {
    let e = b.edge(b.coedge(c).edge);
    if b.coedge(c).reversed { e.range.1 } else { e.range.0 }
}

/// The parameter a coedge ends at.
fn end_param(b: &Brep, c: CoedgeId) -> f64 {
    let e = b.edge(b.coedge(c).edge);
    if b.coedge(c).reversed { e.range.0 } else { e.range.1 }
}

/// The root of the rate along coedge `c` between `a` (parameter, uv, rate) and `z` (parameter, uv),
/// by bisection on the edge parameter.
fn bisect_on(b: &Brep, c: CoedgeId, rate: &Rate, a: (f64, Vec2, f64), z: (f64, Vec2)) -> f64 {
    let e = b.edge(b.coedge(c).edge);
    let Some(curve) = &e.curve else { return a.0 };
    let (mut lo, mut hi) = (a.0, z.0);
    let mut hint = a.1;
    let s0 = a.2.signum();
    for _ in 0..BISECTIONS {
        let m = 0.5 * (lo + hi);
        if m == lo || m == hi {
            break;
        }
        let uv = rate.surface.project_near(curve.eval(m), hint);
        hint = uv;
        if rate.at(uv).signum() == s0 {
            lo = m;
        } else {
            hi = m;
        }
    }
    0.5 * (lo + hi)
}

/// The parameters where `edge` touches the line through `o` along the unit `axis`: the least
/// distances to it, bracketed by samples and pinned by golden-section search, that are within the
/// tolerance, its ends left out.
fn on_line(b: &Brep, edge: EdgeId, o: Point3, axis: Vec3) -> Vec<f64> {
    let e = b.edge(edge);
    let Some(c) = &e.curve else { return Vec::new() };
    let off = |t: f64| {
        let q = c.eval(t) - o;
        (q - axis * q.dot(axis)).norm()
    };
    let n = LINE_SAMPLES;
    let (t0, t1) = e.range;
    let at = |k: usize| t0 + (t1 - t0) * k as f64 / n as f64;
    let mut out: Vec<f64> = Vec::new();
    for k in 1..n {
        let (a, m, z) = (off(at(k - 1)), off(at(k)), off(at(k + 1)));
        if !(m <= a && m <= z) {
            continue;
        }
        let (mut lo, mut hi) = (at(k - 1), at(k + 1));
        for _ in 0..GOLDEN_STEPS {
            let (x, y) = (lo + 0.382 * (hi - lo), lo + 0.618 * (hi - lo));
            if off(x) < off(y) {
                hi = y;
            } else {
                lo = x;
            }
        }
        let t = 0.5 * (lo + hi);
        if off(t) <= tol::LINEAR && out.last().is_none_or(|&s| (t - s).abs() > 1e-9) { // tol: parameters this close are one
            out.push(t);
        }
    }
    out
}

/// Cuts `b` along the curves where `field`, the velocity of its points, lies in its faces. Where the
/// motion holds the line `held` still, the edges are cut where they touch it, so each point the
/// motion holds still on an edge is a vertex.
pub(crate) fn cut(b: &Brep, field: &dyn Fn(Point3) -> Vec3, held: Option<(Point3, Vec3)>) -> Result<Cut> {
    let fields: Vec<&dyn Fn(Point3) -> Vec3> = b.face_ids().map(|_| field).collect();
    cut_by(b, &fields, held)
}

/// One face of the body, with what cutting it needs.
struct Work<'a> {
    id: FaceId,
    dom: Domain,
    rate: Rate<'a>,
    /// The rate below which it is zero.
    eps: f64,
    /// Whether the face is carried along itself: the rate vanishes all over it.
    still: bool,
}

/// [`cut`] with each face's own field, in the order of the body's faces.
pub(crate) fn cut_by(b: &Brep, fields: &[&dyn Fn(Point3) -> Vec3], held: Option<(Point3, Vec3)>) -> Result<Cut> {
    let whole_box = bbox(b);
    let (size, centre) = (whole_box.diagonal(), whole_box.center());
    let faces: Vec<FaceId> = b.face_ids().collect();
    if fields.len() != faces.len() {
        return Err(Error::InvalidInput("a sweep's cut needs a velocity field for each face".into()));
    }
    let works: Vec<Work> = faces
        .iter()
        .zip(fields)
        .map(|(&id, &field)| {
            let face = b.face(id);
            let speed = b.vertex_ids().map(|v| field(b.vertex(v).point).norm()).fold(0.0, f64::max).max(field(centre).norm());
            let eps = tol::ANGULAR * speed.max(f64::MIN_POSITIVE);
            let dom = face_domain(b, id);
            let rate = Rate { surface: &face.surface, out: if face.reversed { -1.0 } else { 1.0 }, field, size };
            let mut pts = dom.interior_points();
            pts.extend(dom.samples().iter().flatten().flatten().copied());
            let still = pts.iter().all(|&uv| rate.at(uv).abs() <= eps);
            Work { id, dom, rate, eps, still }
        })
        .collect();
    let mut places = Places { pool: b.vertex_ids().map(|v| b.vertex(v).point).collect(), splits: BTreeMap::new() };
    if let Some((o, axis)) = held {
        for e in b.edge_ids() {
            for t in on_line(b, e, o, axis) {
                places.on_edge(b, e, t);
            }
        }
    }
    // Where the held line pierces a face, the velocity vanishes and turns over: a curve through
    // there grazes on both sides of it, and its two halves sweep apart from a pole.
    let pierces = |w: &Work| -> Vec<Point3> {
        let Some((o, axis)) = held else { return Vec::new() };
        if w.still {
            return Vec::new();
        }
        let c = (centre - o).dot(axis);
        let line = Curve::Line(Line { origin: o, dir: axis });
        let hits = csi::curve_surface(&line, (c - size, c + size), &w.dom.surface);
        hits.ts.iter().map(|&t| line.eval(t)).filter(|&p| matches!(w.dom.locate(p), Where::Inside(_))).collect()
    };
    let mut traced: Vec<Vec<CutCurve>> = Vec::with_capacity(works.len());
    for w in &works {
        let meets = if w.still { Vec::new() } else { boundary_roots(b, w.id, &w.rate, w.eps) };
        // Each place a curve meets the boundary: a vertex where the boundary passes it, so one on a
        // seam is two, a period apart.
        let mut roots: Vec<Root> = Vec::new();
        for m in &meets {
            let (vertex, point) = places.on_edge(b, b.coedge(m.coedge).edge, m.t);
            let uv = b.coedge_uvs(m.coedge, &[start_param(b, m.coedge), m.t]).get(1).copied().unwrap_or(Vec2::ZERO);
            let seen = roots.iter().any(|r| r.vertex == vertex && (r.uv - uv).norm() <= 1e-9 * (1.0 + uv.norm())); // tol: a hair of the parameters
            if !seen {
                roots.push(Root { vertex, point, uv });
            }
        }
        let curves = if w.still {
            Vec::new()
        } else if let Some(form) = contour::form(&b.face(w.id).surface) {
            let closed = Closed { rate: &w.rate, form, lo: w.dom.lo, hi: w.dom.hi };
            closed_cuts(b, w.id, &closed, &w.dom, (&roots, &pierces(w)), &mut places, w.eps)?
        } else {
            traced_cuts(b, w.id, &w.rate, &w.dom, &roots, &mut places)?
        };
        traced.push(curves);
    }
    let Places { pool, mut splits } = places;
    // The edge pieces between splits, each edge's in order along it.
    let mut pieces: Vec<PieceGeom> = Vec::new();
    let mut whole: Vec<(f64, f64)> = Vec::new();
    let mut of_edge: BTreeMap<EdgeId, Vec<(usize, f64, f64)>> = BTreeMap::new();
    for e in b.edge_ids() {
        let edge = b.edge(e);
        let mut cuts = splits.remove(&e).unwrap_or_default();
        cuts.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut stops = vec![(edge.range.0, edge.start.index())];
        stops.extend(cuts);
        stops.push((edge.range.1, edge.end.index()));
        let curve = edge.curve.clone().map(Rc::new);
        let list = of_edge.entry(e).or_default();
        for w in stops.windows(2) {
            let &[a, z] = w else { continue };
            list.push((pieces.len(), a.0, z.0));
            whole.push(edge.range);
            pieces.push(PieceGeom { curve: curve.clone(), range: (a.0, z.0), v0: a.1, v1: z.1, tol: tol::LINEAR });
        }
    }
    let mut parts = Vec::new();
    let mut curves = Vec::with_capacity(works.len());
    for (i, (w, found)) in works.iter().zip(&traced).enumerate() {
        let face = b.face(w.id);
        let mut boundary: Vec<Vec<Trim>> = Vec::with_capacity(face.loops.len());
        for &lp in &face.loops {
            let mut trims = Vec::new();
            for &c in &b.lp(lp).coedges {
                let co = b.coedge(c);
                let mut list = of_edge.get(&co.edge).cloned().unwrap_or_default();
                if co.reversed {
                    list.reverse();
                }
                let Some(last) = list.last() else {
                    return Err(Error::Numerical("an edge of the body has no piece".into()));
                };
                let mut ts: Vec<f64> = list.iter().map(|&(_, t0, t1)| if co.reversed { t1 } else { t0 }).collect();
                ts.push(if co.reversed { last.1 } else { last.2 });
                let uvs = b.coedge_uvs(c, &ts);
                for ((&(pi, _, _), t), uv) in list.iter().zip(ts.windows(2)).zip(uvs.windows(2)) {
                    let (&[t0, t1], &[uv0, uv1]) = (t, uv) else { continue };
                    let Some(pg) = pieces.get(pi) else { continue };
                    let ends = if co.reversed { (pg.v1, pg.v0) } else { (pg.v0, pg.v1) };
                    trims.push(coedge_trim_with(b, c, pi, pg.curve.clone(), (t0, t1), (uv0, uv1), ends));
                }
            }
            boundary.push(trims);
        }
        let mut cuts = Vec::new();
        curves.push((pieces.len()..pieces.len() + found.len()).collect());
        for tc in found {
            let curve = Rc::new(tc.curve.clone());
            whole.push(tc.range);
            pieces.push(PieceGeom { curve: Some(curve.clone()), range: tc.range, v0: tc.ends.0, v1: tc.ends.1, tol: tol::LINEAR });
            cuts.push(Trim {
                piece: pieces.len() - 1,
                forward: true,
                curve: Some(curve),
                pole: pool.get(tc.ends.0).copied().unwrap_or(Point3::ZERO),
                t0: tc.range.0,
                t1: tc.range.1,
                map: UvMap::Projected,
                uv0: tc.uvs.0,
                uv1: tc.uvs.1,
                v0: tc.ends.0,
                v1: tc.ends.1,
            });
        }
        // A curve that ends at a pole meets the pole's row of parameters at its own `u`.
        let made = split_poles(&mut boundary, &cuts, pieces.len());
        whole.extend(made.iter().map(|pg| pg.range));
        pieces.extend(made);
        let regions = split_face(&face.surface, face.reversed, boundary, cuts, &|_| tol::LINEAR, &|_| false)?;
        for loops in regions {
            let front = if w.still {
                false
            } else {
                let dom = Domain::new(face.surface.clone(), face.reversed, loops.clone());
                let uv = dom
                    .interior_point()
                    .ok_or_else(|| Error::Numerical("a piece of a face cut along its grazing curve is empty".into()))?;
                w.rate.at(uv) > w.eps
            };
            parts.push(Part { surface: face.surface.clone(), reversed: face.reversed, names: face.names.clone(), loops, front, face: i });
        }
    }
    let edges = of_edge.into_iter().map(|(e, list)| (e, list.into_iter().map(|x| x.0).collect())).collect();
    Ok(Cut { pool, pieces, whole, parts, edges, curves })
}

/// The cut's vertices so far, the body's own first, and where they split the body's edges.
struct Places {
    pool: Vec<Point3>,
    splits: BTreeMap<EdgeId, Vec<(f64, usize)>>,
}

/// How near a vertex a point is taken as it, in tolerances.
const SAME_VERTEX: f64 = 10.0;

impl Places {
    /// The point at `t` on `edge` as a vertex: an end of the edge where it lies on one, an earlier
    /// split where it lies on one, else a new vertex splitting the edge there. On a pole it is the
    /// pole's vertex.
    fn on_edge(&mut self, b: &Brep, edge: EdgeId, t: f64) -> (usize, Point3) {
        let e = b.edge(edge);
        let Some(curve) = e.curve.as_ref() else {
            return (e.start.index(), b.vertex(e.start).point);
        };
        let p = curve.eval(t);
        for v in [e.start, e.end] {
            let q = b.vertex(v).point;
            if q.dist(p) <= SAME_VERTEX * tol::LINEAR {
                return (v.index(), q);
            }
        }
        let list = self.splits.entry(edge).or_default();
        for &(_, vi) in list.iter() {
            if let Some(&q) = self.pool.get(vi)
                && q.dist(p) <= SAME_VERTEX * tol::LINEAR
            {
                return (vi, q);
            }
        }
        self.pool.push(p);
        list.push((t, self.pool.len() - 1));
        (self.pool.len() - 1, p)
    }

    /// The vertex where a characteristic curve leaves face `f` at `p` with no root found there: a
    /// pole, or the point of the nearest edge, which the rate vanishes all along.
    fn on_boundary(&mut self, b: &Brep, f: FaceId, p: Point3) -> Result<(usize, Point3)> {
        let reach = 1e-6 * (1.0 + p.norm()); // tol: a millionth of the point's distance from the origin
        for &lp in &b.face(f).loops {
            for &c in &b.lp(lp).coedges {
                let e = b.edge(b.coedge(c).edge);
                if e.curve.is_none() && b.vertex(e.start).point.dist(p) <= reach {
                    return Ok((e.start.index(), b.vertex(e.start).point));
                }
            }
        }
        let (edge, t) = nearest_edge(b, f, p)?;
        Ok(self.on_edge(b, edge, t))
    }

    /// A new vertex inside a face.
    fn inside(&mut self, p: Point3) -> usize {
        self.pool.push(p);
        self.pool.len() - 1
    }
}

/// A place a characteristic curve meets a face's boundary: its vertex, and its parameters on the
/// face there, of which a vertex on a seam has two.
struct Root {
    vertex: usize,
    point: Point3,
    uv: Vec2,
}

/// A characteristic curve across a face, between two of the cut's vertices.
struct CutCurve {
    curve: Curve,
    range: (f64, f64),
    ends: (usize, usize),
    uvs: (Vec2, Vec2),
}

/// A face's characteristic curves where they have a closed form: each run of a branch inside the
/// face, cut where a line of the form crosses another branch or the held line pierces the face
/// (`marks`, with the roots on its boundary), fitted through its exact points.
fn closed_cuts(
    b: &Brep,
    f: FaceId,
    closed: &Closed,
    dom: &Domain,
    marks: (&[Root], &[Point3]),
    places: &mut Places,
    eps: f64,
) -> Result<Vec<CutCurve>> {
    let (roots, pierces) = marks;
    let size = closed.rate.size;
    let on_root = 1e-7 * size; // tol: a ten-millionth of the body's size: a point on a root
    let mut runs: Vec<Run> = Vec::new();
    for (branch, range) in closed.branches(eps) {
        let marks: Vec<f64> = roots
            .iter()
            .filter_map(|r| {
                let at = closed.param_of(branch, r.uv);
                let on = closed.point(branch, at)?.0;
                (on.dist(r.point) <= on_root).then_some(at)
            })
            .collect();
        runs.extend(closed.runs(dom, branch, range, &marks));
    }
    // Each run's stops: its ends, and any crossing inside it, with the vertex there where known.
    let mut stops: Vec<Vec<(f64, Option<usize>)>> = runs.iter().map(|r| vec![(r.s.0, None), (r.s.1, None)]).collect();
    // Where both coefficients vanish on a whole line, a branch crossing it may have no value on it
    // (a torus's two angles trade places there), so the crossing is its limit from the side it runs
    // on; a run that stops at the line ends at the crossing.
    let width = closed.hi.x - closed.lo.x;
    let near = 1e-7 * width; // tol: a ten-millionth of the window's width
    let mut crossings: Vec<(Point3, usize)> = Vec::new();
    for (i, ri) in runs.iter().enumerate() {
        let Branch::AtU { at } = ri.branch else { continue };
        for (j, rj) in runs.iter().enumerate() {
            let (s0, s1) = rj.s;
            if matches!(rj.branch, Branch::AtU { .. } | Branch::Line { .. }) || at < s0 - near || at > s1 + near {
                continue;
            }
            let side = (0.5 * (s0 + s1) - at).signum();
            let Some((p, uv)) = closed.crossing(rj.branch, at, side) else { continue };
            let (v0, v1) = ri.s;
            let reach = 1e-6 * (v1 - v0); // tol: a millionth of the line's length
            if uv.y < v0 - reach || uv.y > v1 + reach {
                continue;
            }
            let v = match crossings.iter().find(|c| c.0.dist(p) <= 1e-6 * size) { // tol: a millionth of the body's size
                Some(c) => c.1,
                None => {
                    let v = places.inside(p);
                    crossings.push((p, v));
                    v
                }
            };
            for (k, s) in [(i, uv.y.clamp(v0, v1)), (j, at.clamp(s0, s1))] {
                let Some(list) = stops.get_mut(k) else { continue };
                match list.iter_mut().find(|x| (x.0 - s).abs() <= near) {
                    Some(stop) => *stop = (stop.0, Some(v)),
                    None => list.push((s, Some(v))),
                }
            }
        }
    }
    let surface = closed.rate.surface;
    for &q in pierces {
        let uv = surface.project(q);
        let mut vertex = None;
        for (run, stop) in runs.iter().zip(stops.iter_mut()) {
            let at = closed.param_of(run.branch, uv);
            let on = closed.point(run.branch, at).map(|x| x.0.dist(q) <= on_root);
            if at > run.s.0 + near && at < run.s.1 - near && on == Some(true) {
                let v = *vertex.get_or_insert_with(|| places.inside(q));
                stop.push((at, Some(v)));
            }
        }
    }
    let poles: Vec<(usize, Point3)> = b
        .face(f)
        .loops
        .iter()
        .flat_map(|&lp| &b.lp(lp).coedges)
        .map(|&c| b.edge(b.coedge(c).edge))
        .filter(|e| e.curve.is_none())
        .map(|e| (e.start.index(), b.vertex(e.start).point))
        .collect();
    let mut out = Vec::new();
    for (run, mut stop) in runs.into_iter().zip(stops) {
        stop.sort_by(|a, b| a.0.total_cmp(&b.0));
        // A pierce at a run's end or at a crossing is one stop with the vertex known there.
        stop.dedup_by(|later, kept| {
            let same = later.0 - kept.0 <= near;
            if same && kept.1.is_none() {
                kept.1 = later.1;
            }
            same
        });
        for w in stop.windows(2) {
            let &[first, second] = w else { continue };
            let mut ends: Vec<(usize, Point3, Vec2)> = Vec::with_capacity(2);
            let mut span = [first.0, second.0];
            let reach = 0.05 * (second.0 - first.0); // tol: a twentieth of the run: how near an end a root counts
            for (k, &(s, known)) in w.iter().enumerate() {
                // Read a hair inside the run: at a crossing the closed form may have no value.
                let inner = s.clamp(first.0 + 1e-3 * near, second.0 - 1e-3 * near); // tol: a thousandth of the stop tolerance
                let Some((p, uv)) = closed.point(run.branch, inner) else {
                    return Err(Error::Numerical("a characteristic curve ends where its closed form has no point".into()));
                };
                // A root this branch passes through near the end, which the face's winding number
                // places only to within the tolerance, is the end exactly.
                let snapped = roots
                    .iter()
                    .filter(|r| grazing::near_image(surface, r.uv, uv))
                    .filter_map(|r| {
                        let at = closed.param_of(run.branch, r.uv);
                        let on = closed.point(run.branch, at)?.0;
                        (on.dist(r.point) <= on_root && (at - s).abs() <= reach).then_some((r, at))
                    })
                    .min_by(|a, b| (a.1 - s).abs().total_cmp(&(b.1 - s).abs()));
                let end = match (known, snapped) {
                    (Some(v), _) => (v, places.pool.get(v).copied().unwrap_or(p), uv),
                    (None, Some((r, at))) => {
                        if let Some(slot) = span.get_mut(k) {
                            *slot = at;
                        }
                        (r.vertex, r.point, r.uv)
                    }
                    (None, None) => {
                        // A run stops where the face's boundary is first within the tolerance. A
                        // branch that runs into an apex beside a seam is that near the seam well
                        // short of the apex, and it ends at the apex, not on the seam. A run that
                        // stopped on a pole already ends there as it is.
                        let on_pole = |q: Point3| q.dist(p) <= 1e-6 * (1.0 + p.norm()); // tol: a millionth of the point's distance from the origin
                        let far = !poles.iter().any(|&(_, q)| on_pole(q));
                        let pole = poles.iter().filter(|_| far).find_map(|&(v, q)| {
                            let off = |s: f64| closed.point(run.branch, s).map_or(f64::INFINITY, |x| x.0.dist(q));
                            let (mut lo, mut hi) = (s - reach, s + reach);
                            for _ in 0..GOLDEN_STEPS {
                                let (x, y) = (lo + 0.382 * (hi - lo), lo + 0.618 * (hi - lo));
                                if off(x) < off(y) {
                                    hi = y;
                                } else {
                                    lo = x;
                                }
                            }
                            let at = 0.5 * (lo + hi);
                            (off(at) <= 1e-10 * size).then_some((v, q, at)) // tol: a ten-billionth of the body's size
                        });
                        match pole {
                            Some((v, q, at)) => {
                                if let Some(slot) = span.get_mut(k) {
                                    *slot = at;
                                }
                                (v, q, uv)
                            }
                            None => {
                                let (v, q) = places.on_boundary(b, f, p)?;
                                (v, q, uv)
                            }
                        }
                    }
                };
                ends.push(end);
            }
            let (Some(&(v0, p0, uv0)), Some(&(v1, p1, uv1))) = (ends.first(), ends.get(1)) else { continue };
            let at = |s: f64| closed.point(run.branch, s).map_or(Point3::ZERO, |x| x.0);
            let (curve, range) = grazing::fit_exact(&at, (span[0], span[1]), (p0, p1), size)?;
            out.push(CutCurve { curve, range, ends: (v0, v1), uvs: (uv0, uv1) });
        }
    }
    // The rate changes sign along the boundary at each root, so a curve leaves the face there;
    // without it a piece of the face would be taken whole for one side.
    let ended = |v: usize| out.iter().any(|c| c.ends.0 == v || c.ends.1 == v);
    if !roots.iter().all(|r| ended(r.vertex)) {
        return Err(Error::Numerical("no characteristic curve was found from a place the boundary crosses one".into()));
    }
    Ok(out)
}

/// A face's characteristic curves traced from root to root.
fn traced_cuts(b: &Brep, f: FaceId, rate: &Rate, dom: &Domain, roots: &[Root], places: &mut Places) -> Result<Vec<CutCurve>> {
    let ends: Vec<(Point3, Vec2)> = roots.iter().map(|r| (r.point, r.uv)).collect();
    let mut used = vec![false; roots.len()];
    let mut out = Vec::new();
    for (s, root) in roots.iter().enumerate() {
        if used.get(s).copied().unwrap_or(true) {
            continue;
        }
        if let Some(slot) = used.get_mut(s) {
            *slot = true;
        }
        let (path, arrival) = grazing::trace(rate, dom, &ends, s)?;
        let end = match arrival {
            Arrival::Root(k) => {
                if used.get(k).copied().unwrap_or(false) && k != s {
                    return Err(Error::Numerical("two characteristic curves end at one point".into()));
                }
                if let Some(slot) = used.get_mut(k) {
                    *slot = true;
                }
                roots.get(k).map_or(root.vertex, |r| r.vertex)
            }
            Arrival::Boundary(p) => places.on_boundary(b, f, p)?.0,
        };
        let (curve, range) = grazing::fit(rate, &path)?;
        let (Some(&first), Some(&last)) = (path.uvs.first(), path.uvs.last()) else {
            return Err(Error::Numerical("a traced characteristic curve has no points".into()));
        };
        out.push(CutCurve { curve, range, ends: (root.vertex, end), uvs: (first, last) });
    }
    Ok(out)
}

/// The edge of face `f` nearest `p`, and the parameter on it of the point nearest `p`.
fn nearest_edge(b: &Brep, f: FaceId, p: Point3) -> Result<(EdgeId, f64)> {
    let mut best: Option<(f64, EdgeId, f64)> = None;
    for &lp in &b.face(f).loops {
        for &c in &b.lp(lp).coedges {
            let e = b.coedge(c).edge;
            let edge = b.edge(e);
            let Some(curve) = &edge.curve else { continue };
            let t = curve.project(p, edge.range.0, edge.range.1);
            let d = curve.eval(t).dist(p);
            if best.is_none_or(|x| d < x.0) {
                best = Some((d, e, t));
            }
        }
    }
    match best {
        Some((d, e, t)) if d <= 1e-6 * (1.0 + p.norm()) => Ok((e, t)), // tol: a millionth of the point's distance from the origin
        _ => Err(Error::Numerical("a characteristic curve leaves its face away from every edge".into())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;
    use crate::envelope::motion::Motion;
    use yack_math::kernel::Frame;

    #[test]
    fn a_circle_touches_a_line_in_its_plane_where_they_meet() {
        // The cylinder's bottom circle (radius 2 about the origin, in z = 0) against the line
        // y = 2, z = 0 along x: they touch where sin t = 1, at t = π/2, once.
        let b = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 5.0, "c").unwrap();
        let circle = b
            .edge_ids()
            .find(|&e| matches!(b.edge(e).curve, Some(Curve::Circle(_))) && b.edge(e).curve.as_ref().is_some_and(|c| c.eval(0.0).z.abs() < 1e-9))
            .unwrap();
        let touches = on_line(&b, circle, Vec3::new(0.0, 2.0, 0.0), Vec3::X);
        let [t] = touches.as_slice() else { panic!("{touches:?}") };
        assert!((t - FRAC_PI_2).abs() < 1e-6, "{t}");
    }

    #[test]
    fn a_cylinder_slid_across_its_axis_is_cut_along_two_generators() {
        // Radius 2, height 5, slid along x: the side's rate cos u vanishes on the generators at
        // u = π/2 and 3π/2. They cut the side's parameter window u ∈ [0, 2π] into three regions: the
        // middle one faces away, and the half facing +x, which runs over the seam, is two regions
        // in front (joined across the seam edge). Each end disc slides along itself: whole, behind.
        // So 5 parts, 2 in front, both on the cylinder. Each circle edge is cut at the two
        // generators' ends (three pieces each), the seam is whole, and two curves cross the side:
        // 3 + 3 + 1 + 2 pieces.
        let b = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 5.0, "c").unwrap();
        let cut = cut(&b, &|_| Vec3::X, None).unwrap();
        assert_eq!(cut.parts.len(), 5);
        let front: Vec<&Part> = cut.parts.iter().filter(|p| p.front).collect();
        assert_eq!(front.len(), 2);
        assert!(front.iter().all(|p| matches!(p.surface, Surface::Cylinder(_))));
        assert_eq!(cut.pieces.len(), 9);
        // The front half's own edge curves lie on the generators x = 0, y = ±2.
        let on_generators = cut.curves.iter().flatten().filter(|&&k| {
            cut.pieces.get(k).is_some_and(|piece| {
                piece.curve.as_ref().is_some_and(|c| {
                    let m = c.eval(0.5 * (piece.range.0 + piece.range.1));
                    m.x.abs() < 1e-9 && (m.y.abs() - 2.0).abs() < 1e-9
                })
            })
        });
        assert_eq!(on_generators.count(), 2);
    }

    /// The unit cube turned a quarter about its middle sweeps its circumscribed cylinder (area π/2, height
    /// 1): as one turn, or as two eighth-turns over one parameter (`Then`), which is the same motion with
    /// poses that differ in the last bits. The second used to be refused: the cut along the tangent
    /// contact of the end face and the inner sheet fell 1.3e-6 mm beside the sheet's own edge, two
    /// pieces for one contact, and three faces round the edge did not pair off.
    #[test]
    fn a_then_of_two_eighth_turns_sweeps_what_the_quarter_turn_does() {
        let cube = yack_build::primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "c").unwrap();
        let eighth = || Motion::Turn { origin: Vec3::new(0.5, 0.5, 0.0), axis: Vec3::Z, from: 0.0, to: std::f64::consts::FRAC_PI_4 };
        let motion = Motion::Then(Box::new(eighth()), Box::new(eighth()));
        let solid = super::super::moving::sweep(&cube, &motion, "s");
        let v = solid.as_ref().map_or(f64::NAN, yack_measure::volume);
        assert!(solid.is_ok() && (v - std::f64::consts::FRAC_PI_2).abs() < 1e-6, "volume {v} against pi/2; {:?}", solid.as_ref().err());
    }
}
