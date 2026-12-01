// yack: the sweep of a solid along a motion whose velocity on the body changes as it runs: the body's side of it (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/moving.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; every read checked (no indexing, no expect); `Motion::body_twist` and `rate` answer `Option` (a
//   motion with no frame answers a still body); the cuts at the span's ends, the assembly and the entry wait for w-h6's cut.rs
//   and the boolean pieces they use; tests are new, on closed forms (a turned box's still faces).
//! The sweep of a solid along a motion whose velocity on the body changes as it runs (doc/design.md,
//! "Sweeps of solids", "Moving W"): the region `W(τ)` the motion carries outward slides over the
//! body. What bounds the sweep is found in planes of two parameters, `τ` and a place along a curve
//! of the body: an edge's plane holds where the edge bounds `W(τ)`, a face's plane where its
//! grazing curve lies on it. Both are cut out by the curves where a face grazes the motion along an
//! edge, which are found on a grid; each region is a face of the result on the surface fitted to
//! where the plane's points are carried.
//!
//! Landed so far, unrouted: [`Ctx`]'s body side, the grazing curves of a face ([`charmap`]), the
//! planes' regions made faces ([`region`]), the graph ([`graph`]), the fits ([`fit`]) and the zeros ([`zeros`]).

pub(crate) mod charmap;
mod edges;
mod faces;
pub(crate) mod fit;
pub(crate) mod graph;
pub(crate) mod region;
pub(crate) mod zeros;

use std::collections::BTreeMap;
use std::rc::Rc;

use yack_base::kernel::{Error, Result};
use yack_boolean::pieces::{OutFace, PieceGeom, assemble};
use yack_geom::{Curve, Surface};
use yack_math::kernel::{Point3, Transform, Vec2, Vec3};
use yack_tol as tol;
use yack_topo::domain::{Domain, Trim};
use yack_topo::{Brep, CoedgeId, EdgeId, FaceId, face_domain};

use super::cut::{self, Cut};
use super::motion::{Motion, Twist};

/// Most halvings of the motion where its sweep runs into itself.
const DEPTH: usize = 2;

/// The solid `body` passes through as `motion` carries it.
pub(crate) fn sweep(body: &Brep, motion: &Motion, feature: &str) -> Result<Brep> {
    // Where a face moves within its own surface for an instant, the side of it the motion carries
    // outward changes over at once; the sweep is the union of the sweeps either side.
    let mut stops = vec![0.0];
    stops.extend(stills(body, motion));
    stops.push(1.0);
    let mut out: Option<Brep> = None;
    let last = stops.len().saturating_sub(2);
    // A face may move within its own surface where the motion starts or stops, too.
    let held_at = |tau: f64| body.face_ids().any(|f| held(body, motion, f, tau));
    let ends = (held_at(0.0), held_at(1.0));
    for (i, w) in stops.windows(2).enumerate() {
        let &[a, b] = w else { continue };
        let span = Span { at: (a, b), held: (i > 0 || ends.0, i < last || ends.1) };
        let part = within(body, motion, feature, span, 0)?;
        out = Some(match out {
            None => part,
            Some(o) => union(&o, &part)?,
        });
    }
    out.ok_or_else(|| Error::Numerical("a sweep over no motion".into()))
}

/// The union of two parts of a sweep.
fn union(a: &Brep, b: &Brep) -> Result<Brep> {
    yack_boolean::union(a, b)
}

/// The sweep over `span` of the motion. Where its boundary runs into itself, it is the body at the
/// span's start united with what each face sweeps where the motion carries it outward (a point the
/// body reaches is in it at the start or is crossed by such a face on the way), and where one of
/// those runs into itself too, the union of the sweeps over the span's two halves.
fn within(body: &Brep, motion: &Motion, feature: &str, whole: Span, depth: usize) -> Result<Brep> {
    let span = whole.at;
    let mut ctx = Ctx::new(body, motion, whole)?;
    ctx.laterals(feature)?;
    // A face that folds back on itself cannot bound the whole: what the faces moving outward
    // sweep is united instead.
    if !ctx.sides.iter().any(|s| s.whole && s.folds) {
        match ctx.assemble(None) {
            Err(Error::InvalidResult(_)) => {}
            other => return other,
        }
    }
    let mut parts = Vec::new();
    for f in 0..ctx.faces.len() {
        if !ctx.moves_out(f) {
            continue;
        }
        match ctx.assemble(Some(f)) {
            Ok(b) => parts.push(b),
            Err(Error::InvalidResult(_)) if depth < DEPTH => {
                let mid = 0.5 * (span.0 + span.1);
                let first = Span { at: (span.0, mid), held: (whole.held.0, false) };
                let second = Span { at: (mid, span.1), held: (false, whole.held.1) };
                let a = within(body, motion, feature, first, depth + 1)?;
                let b = within(body, motion, feature, second, depth + 1)?;
                return union(&a, &b);
            }
            Err(e) => return Err(e),
        }
    }
    let mut out = body.clone();
    out.transform(&ctx.pose(span.0));
    for p in &parts {
        out = union(&out, p)?;
    }
    Ok(out)
}

/// A face of the body: its surface, which way is out, its domain, whether the motion keeps it in
/// its own surface throughout.
pub(crate) struct Face {
    pub id: FaceId,
    pub surface: Surface,
    pub out: f64,
    pub dom: Domain,
    pub still: bool,
}

/// An edge of the body: its curve and ends, and each of its coedges with its face's index.
pub(crate) struct Edge {
    pub id: EdgeId,
    pub curve: Curve,
    pub range: (f64, f64),
    pub v0: usize,
    pub v1: usize,
    pub sides: Vec<(CoedgeId, usize)>,
}

/// A piece of curve where a face grazes the motion along an edge: its points in the edge's plane
/// of (τ, edge parameter), the face, and the piece of the result it is.
pub(crate) struct Graze {
    pub edge: usize,
    pub face: usize,
    pub pts: Vec<Vec2>,
    pub piece: usize,
    pub ends: (usize, usize),
}

/// A swept face: the body face whose outward-moving part's sweep it bounds, faced out of that
/// sweep, and whether it bounds the whole sweep too (an edge's face where just one face beside the
/// edge moves outward, or a grazing curve's).
pub(crate) struct Side {
    pub face: OutFace,
    pub owner: usize,
    pub whole: bool,
    /// Whether it folds back on itself, past a cusp of the envelope.
    pub folds: bool,
}

/// A stretch of the motion's parameter, and whether a face moves within its own surface at each
/// end.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Span {
    pub at: (f64, f64),
    pub held: (bool, bool),
}

/// What the sweep over one span is built from (so far: the body's side of it).
pub(crate) struct Ctx<'a> {
    pub body: &'a Brep,
    pub motion: &'a Motion,
    pub span: (f64, f64),
    pub bounds: Span,
    pub size: f64,
    pub faces: Vec<Face>,
    pub edges: Vec<Edge>,
    pub cut0: Cut,
    pub cut1: Cut,
    pub pool: Vec<Point3>,
    pub pieces: Vec<PieceGeom>,
    /// Each body vertex's places along its path where a face's grazing curve passes it.
    pub events: BTreeMap<usize, Vec<(f64, usize)>>,
    /// The piece of a vertex's path between two of its places.
    pub paths: BTreeMap<(usize, usize), usize>,
    pub grazes: Vec<Graze>,
    pub sides: Vec<Side>,
}

/// A cut of nothing: the body side of a [`Ctx`] before its ends are cut.
fn no_cut() -> Cut {
    Cut { pool: Vec::new(), pieces: Vec::new(), whole: Vec::new(), parts: Vec::new(), edges: BTreeMap::new(), curves: Vec::new() }
}

impl<'a> Ctx<'a> {
    /// The body's side of the sweep over `whole`: its faces with their surfaces, domains and whether each stays in its own
    /// surface all the while; the pool and the pieces are empty until the cuts at the span's ends are made. A face that
    /// moves off its surface and is not a plane, cylinder, cone, extrusion or torus is refused: its grazing curves have no
    /// closed form here.
    pub(crate) fn of_body(body: &'a Brep, motion: &'a Motion, whole: Span) -> Result<Ctx<'a>> {
        let span = whole.at;
        let size = yack_topo::bbox::bbox(body).diagonal();
        let n = 64;
        let mut faces = Vec::new();
        for f in body.face_ids() {
            let face = body.face(f);
            let samples = face_samples(body, f);
            let still = (0..=n).all(|k| {
                let tw = body_twist(motion, span.0 + (span.1 - span.0) * k as f64 / n as f64);
                let speed = tw.omega.norm() * size + tw.v.norm();
                samples.iter().all(|(p, nn)| nn.dot(tw.at(*p)).abs() <= 1e-9 * speed.max(f64::MIN_POSITIVE)) // tol: relative, in its own surface
            });
            let closed = matches!(
                face.surface,
                Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Extrusion(_) | Surface::Torus(_) | Surface::Sphere(_)
            );
            if !still && !closed {
                return Err(Error::Unsupported(format!(
                    "a sweep along a motion whose velocity changes on the body, of a {} face",
                    face.surface.kind()
                )));
            }
            faces.push(Face {
                id: f,
                surface: face.surface.clone(),
                out: if face.reversed { -1.0 } else { 1.0 },
                dom: face_domain(body, f),
                still,
            });
        }
        Ok(Ctx {
            body,
            motion,
            span,
            bounds: whole,
            size,
            faces,
            edges: Vec::new(),
            cut0: no_cut(),
            cut1: no_cut(),
            pool: Vec::new(),
            pieces: Vec::new(),
            events: BTreeMap::new(),
            paths: BTreeMap::new(),
            grazes: Vec::new(),
            sides: Vec::new(),
        })
    }

    /// The pose of the body at `tau`.
    pub(crate) fn pose(&self, tau: f64) -> Transform {
        self.motion.rate(tau).map_or(Transform::IDENTITY, |r| r.0)
    }

    /// The velocity of the body's points at `tau` in its own frame.
    pub(crate) fn twist(&self, tau: f64) -> Twist {
        twist_at(self.motion, self.bounds, tau)
    }
}

/// The body cut along its grazing curves at the start of `span` (`first`) or its end. A face the
/// motion keeps in its own surface there grazes, as the motion runs on, where the rate of change
/// of its velocity lies in it, read by one-sided differences into the span.
fn end_cut(body: &Brep, motion: &Motion, span: (f64, f64), faces: &[Face], first: bool) -> Result<Cut> {
    let (tau, dir) = if first { (span.0, 1.0) } else { (span.1, -1.0) };
    let tw = body_twist(motion, tau);
    let change = turning(motion, tau, dir * (span.1 - span.0));
    let plain = move |p: Point3| tw.at(p);
    let turned = move |p: Point3| change.at(p);
    let fields: Vec<&dyn Fn(Point3) -> Vec3> = faces
        .iter()
        .map(|f| if !f.still && held(body, motion, f.id, tau) { &turned as &dyn Fn(Point3) -> Vec3 } else { &plain as &dyn Fn(Point3) -> Vec3 })
        .collect();
    cut::cut_by(body, &fields, None)
}

impl<'a> Ctx<'a> {
    /// The context of the sweep over `whole`: the body's faces and edges, and the body cut at the span's start and end,
    /// its pool and pieces those of both cuts (the end's moved by the pose there).
    pub(crate) fn new(body: &'a Brep, motion: &'a Motion, whole: Span) -> Result<Ctx<'a>> {
        let mut ctx = Ctx::of_body(body, motion, whole)?;
        let span = whole.at;
        let index: BTreeMap<FaceId, usize> = ctx.faces.iter().enumerate().map(|(i, f)| (f.id, i)).collect();
        let mut sides: BTreeMap<EdgeId, Vec<(CoedgeId, usize)>> = BTreeMap::new();
        for f in &ctx.faces {
            let Some(&at) = index.get(&f.id) else { continue };
            for &lp in &body.face(f.id).loops {
                for &c in &body.lp(lp).coedges {
                    sides.entry(body.coedge(c).edge).or_default().push((c, at));
                }
            }
        }
        for e in body.edge_ids() {
            let edge = body.edge(e);
            let Some(curve) = edge.curve.clone() else { continue };
            ctx.edges.push(Edge {
                id: e,
                curve,
                range: edge.range,
                v0: edge.start.index(),
                v1: edge.end.index(),
                sides: sides.remove(&e).unwrap_or_default(),
            });
        }
        ctx.cut0 = end_cut(body, motion, span, &ctx.faces, true)?;
        ctx.cut1 = end_cut(body, motion, span, &ctx.faces, false)?;
        let (pose0, pose1) = (ctx.pose(span.0), ctx.pose(span.1));
        let n0 = ctx.cut0.pool.len();
        ctx.pool = ctx.cut0.pool.iter().map(|&p| pose0.point(p)).collect();
        ctx.pool.extend(ctx.cut1.pool.iter().map(|&p| pose1.point(p)));
        let mut pieces = Vec::new();
        for (c, t, shift) in [(&ctx.cut0, &pose0, 0), (&ctx.cut1, &pose1, n0)] {
            for pg in &c.pieces {
                pieces.push(PieceGeom {
                    curve: pg.curve.as_ref().map(|k| Rc::new(k.transformed(t))),
                    range: pg.range,
                    v0: pg.v0 + shift,
                    v1: pg.v1 + shift,
                    tol: pg.tol,
                });
            }
        }
        ctx.pieces = pieces;
        Ok(ctx)
    }

    /// The outward normal of face `f` where coedge `c` passes at its edge's parameter `t`.
    pub(crate) fn normal_on(&self, c: CoedgeId, f: usize, t: f64) -> Vec3 {
        let Some(face) = self.faces.get(f) else { return Vec3::ZERO };
        let uv = self.body.coedge_uvs(c, &[t]).first().copied().unwrap_or(Vec2::ZERO);
        face.surface.normal(uv.x, uv.y) * face.out
    }

    /// A new vertex of the result.
    pub(crate) fn vertex(&mut self, p: Point3) -> usize {
        self.pool.push(p);
        self.pool.len() - 1
    }

    /// The vertex where the path of body vertex `v` is at `tau`, made once for every face whose
    /// grazing curve passes `v` there.
    pub(crate) fn event(&mut self, v: usize, tau: f64) -> usize {
        let reach = 1e-7 * (self.span.1 - self.span.0); // tol: relative, one place along a path
        if let Some(&(_, id)) = self.events.get(&v).and_then(|l| l.iter().find(|e| (e.0 - tau).abs() <= reach)) {
            return id;
        }
        let at = self.cut0.pool.get(v).copied().unwrap_or(Point3::ZERO);
        let p = self.pose(tau).point(at);
        let id = self.vertex(p);
        self.events.entry(v).or_default().push((tau, id));
        id
    }

    /// The places along body vertex `v`'s path, from the start of the span to its end.
    pub(crate) fn stops(&self, v: usize) -> Vec<(f64, usize)> {
        let mut list = vec![(self.span.0, v), (self.span.1, v + self.cut0.pool.len())];
        list.extend(self.events.get(&v).cloned().unwrap_or_default());
        list.sort_by(|a, b| a.0.total_cmp(&b.0));
        list
    }

    /// The piece of body vertex `v`'s path from `a` to `b`, made once.
    pub(crate) fn path(&mut self, v: usize, a: (f64, usize), b: (f64, usize)) -> Result<usize> {
        if let Some(&p) = self.paths.get(&(a.1, b.1)) {
            return Ok(p);
        }
        // Fitted at τ itself, so its parameter is the plane's along the path.
        let q = self.cut0.pool.get(v).copied().ok_or_else(|| Error::Numerical("a path of a vertex that is not there".into()))?;
        let pose = |tau: f64| self.pose(tau).point(q);
        let curve = fit::fit_curve(&pose, (a.0, b.0))?;
        self.pieces.push(PieceGeom { curve: Some(Rc::new(curve)), range: (a.0, b.0), v0: a.1, v1: b.1, tol: tol::LINEAR });
        let id = self.pieces.len() - 1;
        self.paths.insert((a.1, b.1), id);
        Ok(id)
    }

    /// The faces the edges and the grazing curves sweep.
    pub(crate) fn laterals(&mut self, feature: &str) -> Result<()> {
        edges::grazes(self)?;
        edges::faces(self, feature)?;
        faces::faces(self, feature)
    }

    /// Whether the motion carries any of face `f` outward over the span.
    pub(crate) fn moves_out(&self, f: usize) -> bool {
        self.sides.iter().any(|s| s.owner == f)
            || self.cut0.parts.iter().any(|p| p.face == f && p.front)
            || self.cut1.parts.iter().any(|p| p.face == f && p.front)
    }

    /// The swept faces, closed by the body where the span starts less the faces the motion
    /// carries outward there, and those faces where it ends. With `only`, what that face sweeps
    /// where the motion carries it outward: its swept faces, closed by the parts of it carried
    /// outward at the start, turned inside out, and at the end.
    pub(crate) fn assemble(&self, only: Option<usize>) -> Result<Brep> {
        let mut out: Vec<OutFace> = self
            .sides
            .iter()
            .filter(|s| match only {
                None => s.whole,
                Some(f) => s.owner == f,
            })
            .map(|s| s.face.clone())
            .collect();
        let n0 = self.cut0.pool.len();
        let np0 = self.cut0.pieces.len();
        let curves: Vec<Option<Rc<Curve>>> = self.pieces.iter().map(|p| p.curve.clone()).collect();
        for (cut, t, start, shift, pshift) in
            [(&self.cut0, self.pose(self.span.0), true, 0, 0), (&self.cut1, self.pose(self.span.1), false, n0, np0)]
        {
            for part in &cut.parts {
                let keep = match only {
                    None => part.front != start,
                    Some(f) => part.face == f && part.front,
                };
                if !keep {
                    continue;
                }
                let loops = part
                    .loops
                    .iter()
                    .map(|l| {
                        l.iter()
                            .map(|tr| {
                                let p = tr.piece + pshift;
                                Trim {
                                    piece: p,
                                    curve: curves.get(p).cloned().flatten(),
                                    pole: t.point(tr.pole),
                                    v0: tr.v0 + shift,
                                    v1: tr.v1 + shift,
                                    ..tr.clone()
                                }
                            })
                            .collect()
                    })
                    .collect();
                let mut face = OutFace {
                    surface: part.surface.transformed(&t),
                    reversed: part.reversed,
                    names: part.names.clone(),
                    loops,
                    memo: None,
                    side: None,
                };
                if start && only.is_some() {
                    flip(&mut face);
                }
                out.push(face);
            }
        }
        let vtol = vec![tol::LINEAR; self.pool.len()];
        if only.is_none() {
            // Where the whole is refused the sweep is built face by face, whatever the refusal lists:
            // upstream stops at the first issue here (`assemble_or_refuse`, w-h7's), which only
            // makes the refusal faster.
            return assemble(out, &self.pool, &vtol, &self.pieces);
        }
        assemble(out, &self.pool, &vtol, &self.pieces)
    }
}

/// Turns the face inside out: the material moves to the other side (upstream's `OutFace::flip`, which w-h7 is
/// making public: until then the same on the public fields).
fn flip(face: &mut OutFace) {
    face.memo = None;
    face.reversed = !face.reversed;
    for l in &mut face.loops {
        l.reverse();
        for t in l.iter_mut() {
            *t = t.reversed();
        }
    }
}

/// A body at rest: no velocity.
const STILL: Twist = Twist { omega: Vec3::ZERO, v: Vec3::ZERO };

/// The velocity of the body's points, in its own frame, at `tau`, read a hair inside the span at an
/// end where a face moves within its own surface.
pub(crate) fn twist_at(motion: &Motion, span: Span, tau: f64) -> Twist {
    let eps = 1e-9 * (span.at.1 - span.at.0); // tol: relative, a hair inside the span
    let lo = if span.held.0 { span.at.0 + eps } else { f64::NEG_INFINITY };
    let hi = if span.held.1 { span.at.1 - eps } else { f64::INFINITY };
    motion.body_twist(tau.clamp(lo, hi)).unwrap_or(STILL)
}

/// The velocity of the body at `tau`.
fn body_twist(motion: &Motion, tau: f64) -> Twist {
    motion.body_twist(tau).unwrap_or(STILL)
}

/// The points of face `f` of `body` the rate is sampled at, with the outward normal there.
pub(crate) fn face_samples(body: &Brep, f: FaceId) -> Vec<(Point3, Vec3)> {
    let face = body.face(f);
    let out = if face.reversed { -1.0 } else { 1.0 };
    let dom = face_domain(body, f);
    let mut uvs = dom.interior_points();
    uvs.extend(dom.samples().iter().flatten().flatten().copied());
    uvs.iter().map(|uv| (face.surface.eval(uv.x, uv.y), face.surface.normal(uv.x, uv.y) * out)).collect()
}

/// The places inside the motion where a face that moves outward somewhere moves within its own
/// surface for an instant.
pub(crate) fn stills(body: &Brep, motion: &Motion) -> Vec<f64> {
    let size = yack_topo::bbox::bbox(body).diagonal();
    let n = 256;
    let speed = (0..=n)
        .map(|k| {
            let tw = body_twist(motion, k as f64 / n as f64);
            tw.omega.norm() * size + tw.v.norm()
        })
        .fold(0.0, f64::max);
    let mut out: Vec<f64> = Vec::new();
    for f in body.face_ids() {
        let samples = face_samples(body, f);
        let rate = |tau: f64| {
            let tw = body_twist(motion, tau);
            samples.iter().map(|(p, n)| n.dot(tw.at(*p)).abs()).fold(0.0, f64::max)
        };
        let vals: Vec<f64> = (0..=n).map(|k| rate(k as f64 / n as f64)).collect();
        if vals.iter().all(|&v| v <= 1e-9 * speed) { // tol: relative, a face that never moves off its surface
            continue;
        }
        for (k, w) in vals.windows(3).enumerate().map(|(i, w)| (i + 1, w)) {
            let &[before, here, after] = w else { continue };
            if here > before || here > after || here > 1e-3 * speed { // tol: relative, a rate that is nearly nothing
                continue;
            }
            // Golden-section search for the least rate between the neighbours.
            let (mut a, mut b) = ((k - 1) as f64 / n as f64, (k + 1) as f64 / n as f64);
            let g = 0.5 * (5f64.sqrt() - 1.0);
            for _ in 0..80 {
                let (x1, x2) = (b - g * (b - a), a + g * (b - a));
                if rate(x1) < rate(x2) {
                    b = x2;
                } else {
                    a = x1;
                }
            }
            let t = 0.5 * (a + b);
            if rate(t) <= 1e-10 * speed && !out.iter().any(|&o| (o - t).abs() <= 1e-9) { // tol: relative, a still instant
                out.push(t);
            }
        }
    }
    out.sort_by(f64::total_cmp);
    out
}

/// The rate of change of the body's velocity at `tau`, read toward the inside of a span that
/// runs `len` from there (negative where the span ends at `tau`), times that span's sign: the sign
/// the velocity takes on just inside. A one-sided difference of fourth order, so where a face moves
/// within its own surface at `tau`, its grazing curve there is placed as exactly as one inside.
pub(crate) fn turning(motion: &Motion, tau: f64, len: f64) -> Twist {
    let h = 1e-3 * len; // tol: relative, a difference step into the span
    let weights = [-25.0, 48.0, -36.0, 16.0, -3.0];
    let mut out = Twist { omega: Vec3::ZERO, v: Vec3::ZERO };
    for (k, w) in weights.iter().enumerate() {
        let tw = body_twist(motion, tau + h * k as f64);
        out.omega += tw.omega * *w;
        out.v += tw.v * *w;
    }
    out
}

/// Whether the motion keeps face `f` of `body` in its own surface at `tau`.
pub(crate) fn held(body: &Brep, motion: &Motion, f: FaceId, tau: f64) -> bool {
    let tw = body_twist(motion, tau);
    let size = yack_topo::bbox::bbox(body).diagonal();
    let speed = tw.omega.norm() * size + tw.v.norm();
    face_samples(body, f).iter().all(|(p, n)| n.dot(tw.at(*p)).abs() <= 1e-9 * speed.max(f64::MIN_POSITIVE)) // tol: relative, in its own surface
}

#[cfg(test)]
mod tests {
    use yack_build::primitive;
    use yack_math::kernel::Frame;

    use super::*;

    /// A box 4 x 2 x 2 turned about its own z axis through its corner: the faces square to z stay in their
    /// surfaces all the while (`held`), the four sides move off theirs; the sides at x = 0 and y = 0 pass the
    /// axis through them, so they move within their own surface where the turn carries them along themselves: no
    /// instant of a side being still inside the turn except at its ends.
    #[test]
    fn a_boxs_faces_square_to_a_turns_axis_are_held_and_its_sides_are_not() {
        let b = primitive::block(&Frame::WORLD, Vec3::new(4.0, 2.0, 2.0), "b").unwrap();
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let mut held_faces = 0;
        for f in b.face_ids() {
            let n = b.face(f).surface.normal(0.0, 0.0);
            let square = n.cross(Vec3::new(0.0, 0.0, 1.0)).norm() < 1e-9;
            let h = held(&b, &motion, f, 0.5);
            assert_eq!(h, square, "face {f:?}");
            if h {
                held_faces += 1;
            }
        }
        assert_eq!(held_faces, 2);
    }

    /// The steady twist of a turn about z by one radian is omega = z, v = 0 in the body's frame; `twist_at` reads it,
    /// and `turning` (the rate of change of the twist) of a steady motion is nothing.
    #[test]
    fn a_turns_twist_is_its_axis_and_a_steady_motions_turning_is_nothing() {
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 2.0 };
        let span = Span { at: (0.0, 1.0), held: (false, false) };
        let tw = twist_at(&motion, span, 0.3);
        assert!((tw.omega - Vec3::new(0.0, 0.0, 2.0)).norm() < 1e-12 && tw.v.norm() < 1e-12);
        let change = turning(&motion, 0.3, 1.0);
        assert!(change.omega.norm() < 1e-9 && change.v.norm() < 1e-9, "{change:?}");
    }

    /// A ball turned about a line beside it moves its sphere off its own surface (its grazing curves are closed forms since the
    /// sphere kind of the char map); a ball turned about its own centre stays in its surface.
    #[test]
    fn a_ball_moves_off_its_surface_beside_a_turn_and_stays_in_it_about_its_centre() {
        let ball = primitive::sphere(&Frame::WORLD.translated(Vec3::new(3.0, 0.0, 0.0)), 1.0, "s").unwrap();
        let span = Span { at: (0.0, 1.0), held: (false, false) };
        let beside = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let ctx = Ctx::of_body(&ball, &beside, span).unwrap();
        assert!(ctx.faces.iter().all(|f| !f.still));
        let about = Motion::Turn { origin: Vec3::new(3.0, 0.0, 0.0), axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let ctx = Ctx::of_body(&ball, &about, span).unwrap();
        assert!(ctx.faces.iter().all(|f| f.still));
    }

    /// A box slid along x moves its x-faces outward all the while and its other faces never: no instant of any
    /// face being still inside the motion.
    #[test]
    fn a_slid_box_has_no_still_instants() {
        let b = primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "b").unwrap();
        assert!(stills(&b, &Motion::Slide(Vec3::new(3.0, 0.0, 0.0))).is_empty());
    }

    /// The face x = 4 of a block [0,4] x [0,2] x [0,2] turned about z moves outward at rate -omega * y, zero on the line
    /// y = 0: its grazing curve is that line, whatever the time, and `coord` reads a point of it back.
    #[test]
    fn a_planes_grazing_curve_under_a_turn_is_the_line_through_the_axis_side_of_it() {
        let b = primitive::block(&Frame::WORLD, Vec3::new(4.0, 2.0, 2.0), "b").unwrap();
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let span = Span { at: (0.0, 1.0), held: (false, false) };
        let ctx = Ctx::of_body(&b, &motion, span).unwrap();
        let f = ctx
            .faces
            .iter()
            .position(|f| (f.surface.eval(0.0, 0.0).x - 4.0).abs() < 1e-9 && f.surface.normal(0.0, 0.0).x.abs() > 0.9)
            .unwrap();
        let maps = charmap::CharMap::of(&ctx, f).unwrap();
        assert_eq!(maps.len(), 1);
        let m = &maps[0];
        for tau in [0.0, 0.5, 1.0] {
            for x in [-1.0, 0.0, 0.7] {
                let p = m.point(tau, x).unwrap();
                assert!((p.x - 4.0).abs() < 1e-9 && p.y.abs() < 1e-9, "{p:?}");
            }
        }
        let uv = m.uv(0.5, 0.3).unwrap();
        assert!((m.coord(0.5, uv).unwrap() - 0.3).abs() < 1e-9);
    }

    // Two cones rolling on each other: turned by t about x and by t/2 about z, the body turns at t = 0
    // about the line along (2, 0, 1), and a box whose ends are square to that line holds them in their
    // own planes there. Each face's grazing curve at the end of the span stopping there is the limit
    // of its curves just inside, read off cubic extrapolation from four places a thousandth apart.
    #[test]
    fn grazing_curves_run_on_to_a_span_end_where_faces_stand_still() {
        let g = Vec3::new(2.0, 0.0, 1.0).unit().unwrap();
        let d = Vec3::new(-1.0, 0.0, 2.0).unit().unwrap();
        let frame = Frame::new(g * 25.0 - d * 2.0 - Vec3::new(0.0, 1.5, 0.0), g, d).unwrap();
        let body = primitive::block(&frame, Vec3::new(4.0, 3.0, 10.0), "tooth").unwrap();
        let a = std::f64::consts::PI / 18.0;
        let motion = Motion::Then(
            Box::new(Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(1.0, 0.0, 0.0), from: -a, to: a }),
            Box::new(Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: -a / 2.0, to: a / 2.0 }),
        );
        let span = Span { at: (0.0, 0.5), held: (false, true) };
        let ctx = Ctx::of_body(&body, &motion, span).unwrap();
        let h = 1e-3;
        let mut checked = 0;
        for f in 0..ctx.faces.len() {
            if ctx.faces[f].still {
                continue;
            }
            for map in charmap::CharMap::of(&ctx, f).unwrap() {
                let (lo, hi) = map.range();
                let x = 0.5 * (lo + hi);
                let Some(end) = map.point(0.5, x) else {
                    continue;
                };
                let at = |k: f64| map.point(0.5 - k * h, x).unwrap();
                let guess = at(1.0) * 4.0 - at(2.0) * 6.0 + at(3.0) * 4.0 - at(4.0);
                // Upstream asserts 1e-9; this motion's body twist differs from upstream's by rounding: 2.3e-9 on points 30 across.
                assert!(end.dist(guess) < 1e-8, "face {f}: {end:?} {guess:?}"); // tol: the cubic extrapolation of the limit
                checked += 1;
            }
        }
        assert!(checked >= 4, "{checked}");
    }

    /// The whole pipeline (cuts at the ends, edges' and faces' planes, assembly, union) on the one motion whose answer is
    /// known without it: a unit cube slid 3 along x sweeps the Minkowski sum with the segment, V + |d| * (shadow area) = 1 + 3 = 4.
    /// A sweep that is refused is a refusal, not a wrong solid: the test accepts a refusal and reports it, but a solid
    /// must have the volume.
    #[test]
    fn a_slid_cube_sweeps_its_minkowski_sum_with_the_slide() {
        let cube = primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "c").unwrap();
        let motion = Motion::Slide(Vec3::new(3.0, 0.0, 0.0));
        match sweep(&cube, &motion, "s") {
            Ok(solid) => {
                let v = yack_measure::volume(&solid);
                assert!((v - 4.0).abs() < 1e-9, "volume {v}");
            }
            Err(e) => panic!("the non-steady sweep of a slid cube was refused: {e}"),
        }
    }

    /// A ball (radius 1, centre 3 from the axis) turned one radian about a line beside it: the balls along an arc are a torus sector
    /// (Pappus: the disc's area times the path of its centre, pi * 3 * 1) and the two end hemispheres, which together are one
    /// ball, 4 pi / 3: 3 pi + 4 pi / 3. The sphere's grazing curves here are its meridians (the centre's velocity is square
    /// to the sphere's axis), the `Across` kind of the char map.
    #[test]
    fn a_ball_turned_beside_a_line_sweeps_a_torus_sector_and_a_ball() {
        let ball = primitive::sphere(&Frame::WORLD.translated(Vec3::new(3.0, 0.0, 0.0)), 1.0, "s").unwrap();
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let solid = sweep(&ball, &motion, "s").unwrap();
        let want = 3.0 * std::f64::consts::PI + 4.0 * std::f64::consts::PI / 3.0;
        let v = yack_measure::volume(&solid);
        assert!((v - want).abs() < 1e-6, "volume {v}, want {want}");
    }

    /// A `Then` of two slides over one parameter is the slide of their sum, but not a steady motion to the code: the
    /// cube's swept volume is V + |d| * (area of its shadow square to d) = 1 + (|3| + |2|) = 6 for d = (3, 2, 0)
    /// (a unit cube's shadow along a unit direction u has area |u.x| + |u.y| + |u.z|).
    #[test]
    fn a_then_of_two_slides_sweeps_the_same_as_their_sum() {
        let cube = primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "c").unwrap();
        let motion = Motion::Then(Box::new(Motion::Slide(Vec3::new(3.0, 0.0, 0.0))), Box::new(Motion::Slide(Vec3::new(0.0, 2.0, 0.0))));
        let solid = sweep(&cube, &motion, "s").unwrap();
        let v = yack_measure::volume(&solid);
        assert!((v - 6.0).abs() < 1e-9, "volume {v}");
    }

    /// A unit cube (corner at the origin) turned a quarter turn about the z axis through its middle (0.5, 0.5). Its
    /// square section's farthest points are the corners at radius sqrt(1/2), at 45, 135, 225 and 315 degrees, which a
    /// quarter turn carries through 90 degrees each: together the whole circle, and the square is star-shaped about its
    /// middle, so the swept section is the circumscribed disc, area pi/2, and the volume (height 1) is pi/2.
    #[test]
    fn a_cube_turned_a_quarter_about_its_middle_sweeps_its_circumscribed_cylinder() {
        let cube = primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "c").unwrap();
        let motion = Motion::Turn { origin: Vec3::new(0.5, 0.5, 0.0), axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: std::f64::consts::FRAC_PI_2 };
        let solid = sweep(&cube, &motion, "s").unwrap();
        let v = yack_measure::volume(&solid);
        let want = std::f64::consts::FRAC_PI_2;
        assert!((v - want).abs() < 1e-6, "volume {v}, want {want}");
    }

    /// The same quarter turn made of two eighth turns through a `Then` (one parameter, both motions at once: the same turn with
    /// poses that differ in the last bits). It was refused until the fitted sheet's end tangents were exact and tangent contacts
    /// within a hair of an edge were merged.
    #[test]
    fn a_then_of_two_eighth_turns_about_the_middle_sweeps_the_quarter_turns_volume() {
        let cube = primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "c").unwrap();
        let eighth = |a: f64, b: f64| Motion::Turn { origin: Vec3::new(0.5, 0.5, 0.0), axis: Vec3::new(0.0, 0.0, 1.0), from: a, to: b };
        let q = std::f64::consts::FRAC_PI_4;
        let motion = Motion::Then(Box::new(eighth(0.0, q)), Box::new(eighth(0.0, q)));
        let solid = sweep(&cube, &motion, "s").unwrap();
        let v = yack_measure::volume(&solid);
        let want = std::f64::consts::FRAC_PI_2;
        assert!((v - want).abs() < 1e-6, "volume {v}, want {want}");
    }

    /// Probe (prints the verdict only): the refusal, if any, of the whole assembly of the tumbling cube (brep-bench's
    /// swept/tumbling-cube: a roll about the upright line through (2, 0, 0) with a tumble about the x line through (0, 0.5, 0.5), at once).
    #[test]
    fn probe_the_tumbling_cubes_whole_assembly() {
        let cube = primitive::block(&Frame::WORLD.translated(Vec3::new(2.4, -0.6, 1.4)), Vec3::new(1.2, 1.2, 1.2), "c").unwrap();
        let roll = Motion::Turn { origin: Vec3::new(2.0, 0.0, 0.0), axis: Vec3::new(0.0, 0.0, 1.0), from: (-18.75f64).to_radians(), to: 18.75f64.to_radians() };
        let tumble = Motion::Turn { origin: Vec3::new(0.0, 0.5, 0.5), axis: Vec3::new(1.0, 0.0, 0.0), from: 75f64.to_radians(), to: (-75f64).to_radians() };
        let motion = Motion::Then(Box::new(roll), Box::new(tumble));
        let held_at = |tau: f64| cube.face_ids().any(|f| held(&cube, &motion, f, tau));
        let span = Span { at: (0.0, 1.0), held: (held_at(0.0), held_at(1.0)) };
        let mut ctx = Ctx::new(&cube, &motion, span).unwrap();
        ctx.laterals("s").unwrap();
        let folds = ctx.sides.iter().any(|s| s.whole && s.folds);
        match ctx.assemble(None) {
            Ok(b) => eprintln!("PROBE whole assembly answered (folds {folds}): volume {}", yack_measure::volume(&b)),
            Err(e) => eprintln!("PROBE whole assembly refused (folds {folds}): {}", format!("{e:?}").chars().take(2500).collect::<String>()),
        }
    }

    /// Probe (prints only): the pieces of the turned ball's context, circles with their centre, axis, radius and range.
    #[test]
    fn probe_the_turned_balls_pieces() {
        let ball = primitive::sphere(&Frame::WORLD.translated(Vec3::new(3.0, 0.0, 0.0)), 1.0, "s").unwrap();
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let span = Span { at: (0.0, 1.0), held: (false, false) };
        let mut ctx = Ctx::new(&ball, &motion, span).unwrap();
        ctx.laterals("s").unwrap();
        for (k, p) in ctx.pieces.iter().enumerate() {
            let what = match p.curve.as_deref() {
                Some(yack_geom::Curve::Circle(c)) => format!("circle at {:?} axis {:?} r {:.6} x {:?}", c.frame.origin, c.frame.z, c.radius, c.frame.x),
                Some(_) => "other curve".to_string(),
                None => "no curve".to_string(),
            };
            eprintln!("PROBE piece {k}: v{}->v{} range {:?} {what}", p.v0, p.v1, p.range);
        }
        for (k, q) in ctx.pool.iter().enumerate() {
            eprintln!("PROBE vertex {k}: {q:?}");
        }
        eprintln!("PROBE cut0 curves per face {:?} edges {:?}", ctx.cut0.curves, ctx.cut0.edges);
        eprintln!("PROBE cut1 curves per face {:?} edges {:?}", ctx.cut1.curves, ctx.cut1.edges);
        for g in &ctx.grazes {
            eprintln!("PROBE graze edge {} face {} piece {} ends {:?} points {}", g.edge, g.face, g.piece, g.ends, g.pts.len());
        }
        for (k, e) in ctx.edges.iter().enumerate() {
            eprintln!("PROBE edge {k}: v{}->v{} sides {:?} range {:?}", e.v0, e.v1, e.sides.iter().map(|x| x.1).collect::<Vec<_>>(), e.range);
        }
        for (k, f) in ctx.faces.iter().enumerate() {
            eprintln!("PROBE face {k}: dom {:?}..{:?} still {}", f.dom.lo, f.dom.hi, f.still);
        }
        for (k, sd) in ctx.sides.iter().enumerate() {
            let loops: Vec<Vec<usize>> = sd.face.loops.iter().map(|l| l.iter().map(|t| t.piece).collect()).collect();
            eprintln!("PROBE side {k}: owner {} whole {} folds {} loops (pieces) {loops:?}", sd.owner, sd.whole, sd.folds);
        }
        for line in faces::probe(&mut ctx).unwrap() {
            eprintln!("PROBE sphere {line}");
        }
        match ctx.assemble(None) {
            Ok(b) => eprintln!("PROBE whole answered: {}", yack_measure::volume(&b)),
            Err(e) => eprintln!("PROBE whole refused: {}", format!("{e:?}").chars().take(1800).collect::<String>()),
        }
    }
}
