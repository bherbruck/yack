// yack: Joining the kept pieces of faces into solids: faces on one surface that share an edge merge
// Adapted from springrep@a03e8a1 src/boolean/sew.rs (MIT, (c) 2026 Springcraft, Inc.).
// Changes: moved from springrep's src/boolean/sew.rs to yack-boolean (M3 W8); paths and visibility only;
// hardened (M3 B5): BTreeMap for every HashMap (each looked up, or walked only into a union-find,
// a set or a sorted list), its four contract panics an early return, its small literals named.
//! Joining the kept pieces of faces into solids: faces on one surface that share an edge merge
//! (carrying every name either had), each edge must be used twice in opposite directions, shells
//! are the connected sets of faces, and a shell enclosing negative volume is a void of the shell
//! around it. The result passes the checker or is an error.

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;
use std::sync::Arc;

use crate::{
    intersect::ssi::same_domain,
    locate::{classify, same_domain_faces},
    topo::domain::{Domain, Trim, UvMap, polygon_area},
};
use crate::{
    Error, Result, check,
    geom::{Curve, Surface},
    math::{Aabb, Point3, Vec2},
    measure, tol,
    topo::{Brep, CoedgeId, CoedgeSpec, EdgeId, FaceMemo, FaceName, PCurve, VertexId, radial},
};

/// An edge piece's geometry, by piece id.
#[derive(Clone, Debug)]
pub struct PieceGeom {
    pub curve: Option<Rc<Curve>>,
    pub range: (f64, f64),
    pub v0: usize,
    pub v1: usize,
    /// The local tolerance of the input edge it was cut from, or [`crate::tol::LINEAR`].
    pub tol: f64,
}

/// A face of the result, before it is placed in an arena.
#[derive(Clone, Debug)]
pub struct OutFace {
    pub surface: Surface,
    pub reversed: bool,
    pub names: BTreeSet<FaceName>,
    pub loops: Vec<Vec<Trim>>,
    /// The memo of an input face this one is an uncut copy of.
    pub memo: Option<Arc<FaceMemo>>,
    /// The input every piece of it was cut from, when they all come from one.
    pub side: Option<usize>,
}

impl OutFace {
    /// Turns the face inside out: the material moves to the other side.
    pub(super) fn flip(&mut self) {
        self.memo = None;
        self.reversed = !self.reversed;
        for l in &mut self.loops {
            l.reverse();
            for t in l.iter_mut() {
                *t = t.reversed();
            }
        }
    }

    fn domain(&self) -> Domain {
        Domain::new(self.surface.clone(), self.reversed, self.loops.clone())
    }
}

/// The root of `i` in the union-find `parent`, every step on the way pointed straight at it.
fn find(parent: &mut [usize], i: usize) -> usize {
    let mut root = i;
    while let Some(&up) = parent.get(root)
        && up != root
    {
        root = up;
    }
    let mut k = i;
    while let Some(slot) = parent.get_mut(k)
        && *slot != root
    {
        k = std::mem::replace(slot, root);
    }
    root
}

/// The trim a face's use names.
fn trim_at(faces: &[OutFace], (f, l, t): Use) -> Option<&Trim> {
    faces.get(f)?.loops.get(l)?.get(t)
}

/// Whether two uses run opposite ways along their piece.
fn opposite(faces: &[OutFace], a: Use, b: Use) -> bool {
    matches!((trim_at(faces, a), trim_at(faces, b)), (Some(x), Some(y)) if x.forward != y.forward)
}

/// Each piece's uses: `(face, loop, trim)`.
fn uses(faces: &[OutFace]) -> BTreeMap<usize, Vec<(usize, usize, usize)>> {
    let mut out: BTreeMap<usize, Vec<(usize, usize, usize)>> = BTreeMap::new();
    for (fi, f) in faces.iter().enumerate() {
        for (li, l) in f.loops.iter().enumerate() {
            for (ti, t) in l.iter().enumerate() {
                out.entry(t.piece).or_default().push((fi, li, ti));
            }
        }
    }
    out
}

/// The most an edge's declared tolerance may grow to carry the deviation of its fitted pcurves
/// from the faces: a marched curve is held to half the linear tolerance of each surface, and a
/// pcurve fitted to it adds its own error, so some are a hair over; one far over is a bad fit.
const DECLARED_CAP: f64 = 5.0 * tol::LINEAR;

/// How far a fitted piece's trim runs from `surface`: the largest distance from the edge's point to
/// the surface point at the trim's parameters, over 64 steps along it.
fn trim_deviation(surface: &Surface, trim: &Trim) -> f64 {
    const STEPS: u32 = 64;
    let mut hint = trim.uv0;
    (0..=STEPS)
        .map(|k| {
            let t = trim.param(f64::from(k) / f64::from(STEPS));
            let uv = trim.uv(surface, t, hint);
            hint = uv;
            surface.eval(uv.x, uv.y).dist(trim.point(t))
        })
        .fold(0.0, f64::max)
}

/// The tolerance to declare for an edge now held at `current` whose trim deviates `deviation` from
/// its face: `current` while the deviation is within it, else the deviation with a tenth over for
/// the points the checker samples between mine, and a refusal beyond [`DECLARED_CAP`].
fn declared_tolerance(current: f64, deviation: f64) -> Result<f64> {
    if deviation <= current {
        return Ok(current);
    }
    if deviation > DECLARED_CAP {
        return Err(Error::Numerical(format!(
            "an edge's pcurve is {deviation:e} mm off its face, more than the {DECLARED_CAP:e} an edge's tolerance may be declared at"
        )));
    }
    Ok(1.1 * deviation)
}

/// A face's use of a piece: the face, the loop and the trim.
pub(super) type Use = (usize, usize, usize);

/// Takes out each slit no other face uses: a loop that runs along a piece and straight back, as a
/// face does along a contact, where the result keeps nothing on the contact's other side. A loop
/// left with nothing is dropped.
fn drop_lone_slits(faces: &mut [OutFace]) {
    loop {
        let all = uses(faces);
        let mut changed = false;
        for f in faces.iter_mut() {
            for l in &mut f.loops {
                let n = l.len();
                if n < 2 {
                    continue;
                }
                // each trim with the one after it, the last with the first
                let back = l.iter().zip(l.iter().cycle().skip(1)).position(|(a, b)| {
                    a.piece == b.piece
                        && a.forward != b.forward
                        && all.get(&a.piece).is_some_and(|us| us.len() == 2)
                });
                if let Some(i) = back {
                    let j = (i + 1) % n;
                    let (lo, hi) = (i.min(j), i.max(j));
                    l.remove(hi);
                    l.remove(lo);
                    // An uncut copy's memo describes the loops it came with.
                    f.memo = None;
                    changed = true;
                }
            }
            f.loops.retain(|l| !l.is_empty());
        }
        if !changed {
            break;
        }
    }
}

/// Where pieces of a result touch along an edge, more than two faces use one piece of it. Ordered
/// round the edge, each use pairs with its neighbour across the wedge of material both bound: its
/// partner. Each use's place round the edge is read a short step into its face, where faces that
/// leave the edge tangent to each other, as a cylinder lying on a plane does, have parted. Only
/// pieces with more than two uses are paired here; a piece's two uses are each other's partners.
pub(super) fn pair_uses(faces: &[OutFace], pieces: &[PieceGeom]) -> Result<BTreeMap<Use, Use>> {
    Ok(around_uses(faces, pieces)?.0)
}

/// [`pair_uses`], and each use's neighbour across the empty wedge beside it.
fn around_uses(
    faces: &[OutFace],
    pieces: &[PieceGeom],
) -> Result<(BTreeMap<Use, Use>, BTreeMap<Use, Use>)> {
    let mut out = BTreeMap::new();
    let mut beside = BTreeMap::new();
    let mut shared: Vec<(usize, Vec<Use>)> = uses(faces)
        .into_iter()
        .filter(|(p, us)| us.len() > 2 && pieces.get(*p).is_some_and(|pg| pg.curve.is_some()))
        .collect();
    shared.sort_by_key(|x| x.0);
    for (piece, us) in shared {
        let Some((pg, c)) = pieces.get(piece).and_then(|pg| Some((pg, pg.curve.as_ref()?))) else {
            continue;
        };
        let (m, d) = c.d1(0.5 * (pg.range.0 + pg.range.1));
        let refused = || {
            Error::InvalidResult(vec![format!(
                "the {} faces round the edge through ({:.6}, {:.6}, {:.6}) do not pair off",
                us.len(),
                m.x,
                m.y,
                m.z
            )])
        };
        let t = d.unit().ok_or_else(refused)?;
        let len = radial::length(c, pg.range);
        let sides: Vec<radial::Side> = us
            .iter()
            .map(|&u| {
                let (face, tr) = (faces.get(u.0)?, trim_at(faces, u)?);
                Some(radial::Side {
                    surface: &face.surface,
                    reversed: face.reversed,
                    travel: if tr.t1 >= tr.t0 { t } else { -t },
                })
            })
            .collect::<Option<_>>()
            .ok_or_else(refused)?;
        let (pairs, besides) = radial::round(m, t, len, &sides).ok_or_else(refused)?;
        for (into, found) in [(&mut out, pairs), (&mut beside, besides)] {
            for (i, j) in found {
                let (Some(&a), Some(&b)) = (us.get(i), us.get(j)) else {
                    return Err(refused());
                };
                into.insert(a, b);
                into.insert(b, a);
            }
        }
    }
    Ok((out, beside))
}

fn outward_at(f: &OutFace, p: Point3) -> crate::math::Vec3 {
    let uv = f.surface.project(p);
    let n = f.surface.normal(uv.x, uv.y);
    if f.reversed { -n } else { n }
}

/// Moves `uv` by whole periods of `s` to lie nearest `to`.
fn period_shift(s: &Surface, uv: Vec2, to: Vec2) -> Vec2 {
    let f = |x: f64, t: f64, p: Option<f64>| match p {
        Some(p) => ((t - x) / p).round() * p,
        None => 0.0,
    };
    Vec2::new(f(uv.x, to.x, s.u_period()), f(uv.y, to.y, s.v_period()))
}

/// How far apart two parameter-plane points are, in mm along the surface where it has extent and
/// in parameter units where it does not, so two places on a pole stay apart.
fn uv_gap(s: &Surface, a: Vec2, b: Vec2) -> f64 {
    let (_, su, sv) = s.d1(a.x, a.y);
    (a.x - b.x).abs() * su.norm().max(1.0) + (a.y - b.y).abs() * sv.norm().max(1.0)
}

/// `uv = cu·u' + cv·v' + c`: one surface's parameters in terms of another's with the same points.
#[derive(Clone, Copy, Debug)]
pub(super) struct UvAffine {
    cu: Vec2,
    cv: Vec2,
    c: Vec2,
}

impl UvAffine {
    const IDENTITY: UvAffine = UvAffine {
        cu: Vec2::new(1.0, 0.0),
        cv: Vec2::new(0.0, 1.0),
        c: Vec2::ZERO,
    };

    pub(super) fn point(&self, p: Vec2) -> Vec2 {
        self.cu * p.x + self.cv * p.y + self.c
    }

    fn dir(&self, d: Vec2) -> Vec2 {
        self.cu * d.x + self.cv * d.y
    }

    fn trim(&self, t: &Trim) -> Trim {
        let mut out = t.clone();
        out.uv0 = self.point(t.uv0);
        out.uv1 = self.point(t.uv1);
        if let UvMap::Affine { origin, dir } = t.map {
            out.map = UvMap::Affine {
                origin: self.point(origin),
                dir: self.dir(dir),
            };
        }
        out
    }
}

/// The affine map from `m`'s parameters to `base`'s, when one exists: planes in any frames, and
/// surfaces of revolution about one axis, whose angles and heights differ by sign and offset.
pub(super) fn uv_affine(base: &Surface, m: &Surface) -> Option<UvAffine> {
    if base == m {
        return Some(UvAffine::IDENTITY);
    }
    let at = |uv: Vec2| base.project_near(m.eval(uv.x, uv.y), Vec2::ZERO);
    let (o, pu, pv) = (at(Vec2::ZERO), Vec2::new(0.25, 0.0), Vec2::new(0.0, 0.25));
    let (au, av) = (at(pu), at(pv));
    let step = |a: Vec2| a + period_shift(base, a, o) - o;
    let map = UvAffine {
        cu: step(au) * 4.0,
        cv: step(av) * 4.0,
        c: o,
    };
    let checks = [
        Vec2::new(0.6, -0.3),
        Vec2::new(-1.1, 0.45),
        Vec2::new(2.0, 0.2),
    ];
    checks
        .iter()
        .all(|&q| {
            let want = m.eval(q.x, q.y);
            let got = map.point(q);
            base.eval(got.x, got.y).dist(want) <= 10.0 * crate::tol::LINEAR
        })
        .then_some(map)
}

/// How far apart, in mm along the surface, two members' images of one place may be and still be one:
/// an edge two members share there is inside the merged face, and a loop closes on its start.
const MERGE_GAP: f64 = 1e-5; // tol: a gap between parameter-plane images, in mm along the surface

/// The faces of `group` as one face on the first's surface, or `None` when they do not make one
/// face with closed parameter-plane loops and a single outer loop. Each member is mapped onto the
/// first's parameters and moved by whole periods to meet its neighbours; an edge two members share
/// at one place in the parameter plane is inside the merged face, and one they share a period
/// apart is its seam.
fn merge_group(
    faces: &[OutFace],
    group: &[usize],
    vtol: &[f64],
    contact: &BTreeSet<usize>,
) -> Option<OutFace> {
    // An imported vertex's edges end anywhere in its sphere, so their images part by up to twice
    // its tolerance.
    let gap = |v: usize| vtol.get(v).map_or(MERGE_GAP, |&t| (2.0 * t).max(MERGE_GAP));
    let group: Vec<&OutFace> = group.iter().map(|&m| faces.get(m)).collect::<Option<_>>()?;
    let base = *group.first()?;
    let s = &base.surface;
    let mut members: Vec<Vec<Trim>> = Vec::new();
    for face in &group {
        let map = uv_affine(s, &face.surface)?;
        members.push(face.loops.iter().flatten().map(|t| map.trim(t)).collect());
    }
    let mut uses: BTreeMap<usize, Vec<(usize, usize)>> = BTreeMap::new();
    for (k, ts) in members.iter().enumerate() {
        for (i, t) in ts.iter().enumerate() {
            uses.entry(t.piece).or_default().push((k, i));
        }
    }
    // Each member's shift by whole periods, spread from the first across the pieces they share.
    let mut shift: Vec<Option<Vec2>> = vec![None; members.len()];
    *shift.first_mut()? = Some(Vec2::ZERO);
    let mut queue = vec![0];
    while let Some(k) = queue.pop() {
        let sk = (*shift.get(k)?)?;
        for (i, t) in members.get(k)?.iter().enumerate() {
            for &(j, ti) in uses.get(&t.piece)? {
                if shift.get(j)?.is_some() || (j, ti) == (k, i) {
                    continue;
                }
                let here = t.mid_uv(s) + sk;
                let there = members.get(j)?.get(ti)?.mid_uv(s);
                *shift.get_mut(j)? = Some(period_shift(s, there, here));
                queue.push(j);
            }
        }
    }
    let mut trims: Vec<Trim> = Vec::new();
    for (ts, d) in members.iter().zip(&shift) {
        let d = (*d)?;
        for t in ts {
            let mut t = t.clone();
            t.uv0 = t.uv0 + d;
            t.uv1 = t.uv1 + d;
            if let UvMap::Affine { origin, dir } = t.map {
                t.map = UvMap::Affine {
                    origin: origin + d,
                    dir,
                };
            }
            trims.push(t);
        }
    }
    let mids: Vec<Vec2> = trims.iter().map(|t| t.mid_uv(s)).collect();
    let mut inside = vec![false; trims.len()];
    for (i, (ti, mi)) in trims.iter().zip(&mids).enumerate() {
        for (j, (tj, mj)) in trims.iter().zip(&mids).enumerate().skip(i + 1) {
            // A contact stays: the merged face runs along it both ways, as along a seam.
            if ti.piece == tj.piece && !contact.contains(&ti.piece) && uv_gap(s, *mi, *mj) <= MERGE_GAP {
                for k in [i, j] {
                    *inside.get_mut(k)? = true;
                }
            }
        }
    }
    let trims: Vec<Trim> = trims
        .into_iter()
        .zip(inside)
        .filter_map(|(t, i)| (!i).then_some(t))
        .collect();
    let mut used = vec![false; trims.len()];
    let mut loops: Vec<Vec<Trim>> = Vec::new();
    while let Some(first) = used.iter().position(|u| !u) {
        *used.get_mut(first)? = true;
        let start = trims.get(first)?;
        let mut lp = vec![start.clone()];
        loop {
            let last = lp.last()?;
            let (v, at) = (last.v1, last.uv1);
            if v == start.v0 && uv_gap(s, at, start.uv0) <= gap(v) {
                break;
            }
            let next = trims
                .iter()
                .zip(&used)
                .position(|(t, &u)| !u && t.v0 == v && uv_gap(s, t.uv0, at) <= gap(v))?;
            *used.get_mut(next)? = true;
            lp.push(trims.get(next)?.clone());
        }
        loops.push(lp);
    }
    let sigma = if base.reversed { -1.0 } else { 1.0 };
    let areas: Vec<f64> = loops
        .iter()
        .map(|l| {
            let mut pts = Vec::new();
            for t in l {
                let pl = t.polyline(s, 16);
                let (_, all_but_last) = pl.split_last()?;
                pts.extend(all_but_last.iter().map(|p| Vec2::new(sigma * p.x, p.y)));
            }
            Some(polygon_area(&pts))
        })
        .collect::<Option<_>>()?;
    let outer: Vec<usize> = areas.iter().enumerate().filter(|&(_, &a)| a > 0.0).map(|(i, _)| i).collect();
    let &[o] = outer.as_slice() else {
        return None;
    };
    let mut ordered = vec![loops.get(o)?.clone()];
    for (i, l) in loops.into_iter().enumerate() {
        if i != o {
            ordered.push(l);
        }
    }
    let names = group.iter().flat_map(|face| face.names.iter().cloned()).collect();
    let side = base.side.filter(|&k| group.iter().all(|face| face.side == Some(k)));
    Some(OutFace {
        surface: s.clone(),
        reversed: base.reversed,
        names,
        loops: ordered,
        memo: None,
        side,
    })
}

/// Faces on one surface, facing one way, that share an edge become one face.
pub(super) fn merge_same_domain(
    faces: Vec<OutFace>,
    pieces: &[PieceGeom],
    vtol: &[f64],
    partners: &BTreeMap<Use, Use>,
) -> Vec<OutFace> {
    let n = faces.len();
    let mut parent: Vec<usize> = (0..n).collect();
    let domains: Vec<std::cell::OnceCell<Domain>> = (0..n).map(|_| Default::default()).collect();
    let domain = |i: usize| {
        let (cell, face) = (domains.get(i)?, faces.get(i)?);
        Some(cell.get_or_init(|| face.domain()))
    };
    let same = |f: usize, g: usize| {
        let (Some(a), Some(b)) = (faces.get(f), faces.get(g)) else {
            return false;
        };
        same_domain(&a.surface, &b.surface)
            || domain(f).zip(domain(g)).is_some_and(|(x, y)| same_domain_faces(x, y))
    };
    let mut members: Vec<Vec<usize>> = (0..n).map(|i| vec![i]).collect();
    // Two faces merge across a piece they are partners on: its only two uses, or a pair of its
    // uses that bound one wedge of material where every face using it lies on that one surface, as
    // coplanar faces of both inputs do. Elsewhere a piece more faces use is a contact, where pieces
    // of the result touch, and the faces either side of it stay apart.
    let mut pairs: Vec<(usize, usize, usize)> = Vec::new();
    let mut contact: BTreeSet<usize> = BTreeSet::new();
    for (piece, us) in uses(&faces) {
        let one_surface = us.first().is_some_and(|first| us.iter().all(|u| same(first.0, u.0)));
        if us.len() > 2 && !one_surface {
            contact.insert(piece);
        }
        for (i, &x) in us.iter().enumerate() {
            for &y in us.iter().skip(i + 1) {
                let partners = if us.len() == 2 {
                    opposite(&faces, x, y)
                } else {
                    one_surface && partners.get(&x) == Some(&y)
                };
                if x.0 != y.0 && partners {
                    pairs.push((piece, x.0, y.0));
                }
            }
        }
    }
    pairs.sort_unstable();
    for (piece, f, g) in pairs {
        if !same(f, g) {
            continue;
        }
        let Some((pg, c)) = pieces.get(piece).and_then(|pg| Some((pg, pg.curve.as_ref()?))) else {
            continue;
        };
        let m = c.eval(0.5 * (pg.range.0 + pg.range.1));
        let (Some(face_f), Some(face_g)) = (faces.get(f), faces.get(g)) else {
            continue;
        };
        if outward_at(face_f, m).dot(outward_at(face_g, m)) <= 0.0 {
            continue;
        }
        let (rf, rg) = (find(&mut parent, f), find(&mut parent, g));
        if rf == rg {
            continue;
        }
        // The merged face lies on its root's surface, so every face joining it must lie on that
        // surface too: surfaces each within the tolerance of the next can drift apart along a run.
        let (root, other) = (rf.min(rg), rf.max(rg));
        if !members.get(other).is_some_and(|ms| ms.iter().all(|&x| same(root, x))) {
            continue;
        }
        if let Some(up) = parent.get_mut(other) {
            *up = root;
        }
        let moved = members.get_mut(other).map(std::mem::take).unwrap_or_default();
        if let Some(into) = members.get_mut(root) {
            into.extend(moved);
        }
    }
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..n {
        let r = find(&mut parent, i);
        groups.entry(r).or_default().push(i);
    }
    // in the roots' order
    let mut out = Vec::new();
    for g in groups.values() {
        let merged = if g.len() == 1 { None } else { merge_group(&faces, g, vtol, &contact) };
        match merged {
            Some(f) => out.push(f),
            None => out.extend(g.iter().filter_map(|&i| faces.get(i)).cloned()),
        }
    }
    out
}

/// Every edge must be used by two coedges running opposite ways, or by pairs of them where pieces
/// touch along it, and a pole by one.
fn check_uses(faces: &[OutFace], pieces: &[PieceGeom], partners: &BTreeMap<Use, Use>) -> Result<()> {
    let mut issues = Vec::new();
    for (piece, us) in uses(faces) {
        let Some(pg) = pieces.get(piece) else {
            issues.push(format!("a trim runs along piece {piece}, which does not exist"));
            continue;
        };
        if pg.curve.is_none() {
            if us.len() != 1 {
                issues.push(format!("a pole is used {} times", us.len()));
            }
            continue;
        }
        let Some(dirs) = us.iter().map(|&u| trim_at(faces, u).map(|t| t.forward)).collect::<Option<Vec<bool>>>()
        else {
            issues.push(format!("a use of piece {piece} names a trim that does not exist"));
            continue;
        };
        let paired = dirs.len() > 2
            && dirs.len().is_multiple_of(2)
            && us.iter().all(|&u| partners.get(&u).is_some_and(|&p| opposite(faces, u, p)));
        // two uses running opposite ways are the one sound use of an edge besides pairs
        let opposed = matches!(dirs.as_slice(), [a, b] if a != b);
        if !paired && !opposed
            && let Some(c) = pg.curve.as_ref()
        {
            let p = c.eval(0.5 * (pg.range.0 + pg.range.1));
            // Who uses it, and which other pieces join the same two vertices (a twin that was not
            // merged would show here).
            let users: Vec<String> = us
                .iter()
                .filter_map(|&u| {
                    let (t, f) = (trim_at(faces, u)?, faces.get(u.0)?);
                    Some(format!(
                        "face {} ({}) {} v{} to v{}",
                        u.0,
                        f.surface.kind(),
                        if t.forward { "fwd" } else { "back" },
                        t.v0,
                        t.v1
                    ))
                })
                .collect();
            let twins: Vec<String> = pieces
                .iter()
                .enumerate()
                .filter(|&(i, q)| {
                    i != piece && q.curve.is_some() && (q.v0.min(q.v1), q.v0.max(q.v1)) == (pg.v0.min(pg.v1), pg.v0.max(pg.v1))
                })
                .map(|(i, q)| {
                    format!(
                        "piece {i} ({}, used {}x, tol {:e})",
                        q.curve.as_ref().map_or("-", |c| c.kind()),
                        uses(faces).get(&i).map_or(0, Vec::len),
                        q.tol
                    )
                })
                .collect();
            issues.push(format!(
                "the edge through ({:.6}, {:.6}, {:.6}) would be used by {} faces{} [piece {piece} ({}, v{} to v{}, tol {:e}); by {}; same vertices: {}]",
                p.x,
                p.y,
                p.z,
                dirs.len(),
                if dirs.len() == 2 {
                    " in the same direction"
                } else {
                    ""
                },
                c.kind(),
                pg.v0,
                pg.v1,
                pg.tol,
                users.join(", "),
                twins.join(", ")
            ));
        }
    }
    if issues.is_empty() {
        Ok(())
    } else {
        issues.sort();
        Err(Error::InvalidResult(issues))
    }
}

/// What [`build`] makes: the arena, each face's input side, and each face use's coedge.
type Built = (Brep, Vec<Option<usize>>, BTreeMap<Use, CoedgeId>);

/// A solid to build: its sheets, each a list of faces, the outer ones first, and how many are
/// outer.
type SolidPlan = (Vec<Vec<usize>>, usize);

/// An arena holding `faces`, grouped into solids of sheets, with each face use's coedge. With
/// `share`, a solid's sheets share the vertices and edges where they touch; without, each sheet
/// has its own, as a trial of each sheet alone needs.
fn build(
    faces: &[OutFace],
    solids: &[SolidPlan],
    pool: &[Point3],
    vtol: &[f64],
    pieces: &[PieceGeom],
    share: bool,
) -> Result<Built> {
    let missing = || Error::Numerical("a face to sew names a piece or vertex that does not exist".into());
    let mut b = Brep::new();
    let mut sides = Vec::new();
    let mut coedge_of: BTreeMap<Use, CoedgeId> = BTreeMap::new();
    // One vertex per solid at each point: pieces of a solid that touch at a point share it, while
    // separate solids that touch there close round their own.
    let mut verts: BTreeMap<(usize, usize), VertexId> = BTreeMap::new();
    let mut edges: BTreeMap<(usize, usize), EdgeId> = BTreeMap::new();
    let mut sheet = 0usize;
    for (si, (sheets, outer)) in solids.iter().enumerate() {
        let mut shell_ids = Vec::new();
        for faces_of in sheets {
            sheet += 1;
            let key = if share { si } else { sheet };
            let mut face_ids = Vec::new();
            for &fi in faces_of {
                let f = faces.get(fi).ok_or_else(missing)?;
                let id = b.add_face(f.surface.clone(), f.reversed, f.names.iter().cloned());
                for (li, l) in f.loops.iter().enumerate() {
                    let mut specs = Vec::new();
                    for t in l {
                        let e = match edges.get(&(t.piece, key)) {
                            Some(&e) => e,
                            None => {
                                let pg = pieces.get(t.piece).ok_or_else(missing)?;
                                let mut vertex = |b: &mut Brep, i: usize| -> Result<VertexId> {
                                    if let Some(&v) = verts.get(&(i, key)) {
                                        return Ok(v);
                                    }
                                    let (&p, &t) = (pool.get(i).ok_or_else(missing)?, vtol.get(i).ok_or_else(missing)?);
                                    let v = b.add_vertex(p);
                                    b.set_vertex_tolerance(v, t);
                                    verts.insert((i, key), v);
                                    Ok(v)
                                };
                                let (v0, v1) = (vertex(&mut b, pg.v0)?, vertex(&mut b, pg.v1)?);
                                let e = match &pg.curve {
                                    Some(c) => b.add_edge((**c).clone(), pg.range, v0, v1),
                                    None => b.add_degenerate_edge(v0, pg.range),
                                };
                                b.set_edge_tolerance(e, pg.tol);
                                edges.insert((t.piece, key), e);
                                e
                            }
                        };
                        // A marched curve's pcurves are fitted: the edge declares the most they
                        // deviate from the face, within a cap, as the checker holds them to it.
                        if matches!(pieces.get(t.piece).and_then(|g| g.curve.as_deref()), Some(Curve::Intersection(_))) {
                            let current = b.edge_tolerance(e);
                            let wanted = declared_tolerance(current, trim_deviation(&f.surface, t))?;
                            if wanted > current {
                                b.set_edge_tolerance(e, wanted);
                            }
                        }
                        let pcurve = match &t.map {
                            UvMap::Affine { origin, dir } => PCurve::Affine {
                                origin: *origin,
                                dir: *dir,
                            },
                            UvMap::Projected => PCurve::Projected { seed: t.uv0 },
                            UvMap::Fitted(fit) => PCurve::Fitted {
                                curve: Box::new((**fit).clone()),
                            },
                        };
                        specs.push(CoedgeSpec {
                            edge: e,
                            reversed: !t.forward,
                            pcurve,
                        });
                    }
                    let lp = b.add_loop(id, specs);
                    for (ti, &c) in b.lp(lp).coedges.iter().enumerate() {
                        coedge_of.insert((fi, li, ti), c);
                    }
                }
                if let Some(m) = &f.memo {
                    b.share_memo(id, m.clone());
                }
                sides.push(f.side);
                face_ids.push(id);
            }
            shell_ids.push(b.add_shell(face_ids));
        }
        b.add_solid_of(shell_ids, *outer);
    }
    Ok((b, sides, coedge_of))
}

/// The solid one closed sheet of `faces` bounds, each face kept as it is: neighbours on one
/// surface stay apart, as a face cut along a curve another operation needs as an edge. Nothing is
/// paired, merged or sorted into sheets: the caller supplies one closed sheet whose pieces are each
/// used by two faces running opposite ways, and the result must pass the validity checker.
/// (Idea from springrep@f2ad60e's `assemble_as_cut`, MIT OR Apache-2.0; written afresh.)
pub fn assemble_as_cut(faces: Vec<OutFace>, pool: &[Point3], vtol: &[f64], pieces: &[PieceGeom]) -> Result<Brep> {
    let plan: Vec<SolidPlan> = vec![(vec![(0..faces.len()).collect()], 1)];
    let (b, _, _) = build(&faces, &plan, pool, vtol, pieces, true)?;
    let issues = check::check(&b);
    if issues.is_empty() {
        Ok(b)
    } else {
        Err(Error::InvalidResult(issues.into_iter().map(|i| i.to_string()).collect()))
    }
}

/// The average thickness below which a separate sheet of a result holds no material.
const THIN: f64 = 10.0 * tol::LINEAR;

/// The result solid from its faces. `vtol` is each pool vertex's local tolerance.
pub fn assemble(
    faces: Vec<OutFace>,
    pool: &[Point3],
    vtol: &[f64],
    pieces: &[PieceGeom],
) -> Result<Brep> {
    if faces.is_empty() {
        return Ok(Brep::new());
    }
    let mut faces = faces;
    drop_lone_slits(&mut faces);
    // Pair first: faces on one surface that meet only where pieces of the result touch must not
    // merge across the contact.
    let partners = pair_uses(&faces, pieces)?;
    let faces = merge_same_domain(faces, pieces, vtol, &partners);
    let (partners, beside) = around_uses(&faces, pieces)?;
    check_uses(&faces, pieces, &partners)?;
    let n = faces.len();
    let all = uses(&faces);
    // the smaller root of the two becomes the root of both
    let join = |parent: &mut [usize], a: usize, c: usize| {
        let (a, c) = (find(parent, a), find(parent, c));
        if a != c
            && let Some(up) = parent.get_mut(a.max(c))
        {
            *up = a.min(c);
        }
    };
    // Sheets: faces joined across each piece to their partners.
    let mut parent: Vec<usize> = (0..n).collect();
    for us in all.values() {
        if let [x, y] = us.as_slice() {
            join(&mut parent, x.0, y.0);
        } else {
            for u in us {
                if let Some(p) = partners.get(u) {
                    join(&mut parent, u.0, p.0);
                }
            }
        }
    }
    let mut sheets: Vec<Vec<usize>> = Vec::new();
    let mut sheet_of = vec![0usize; n];
    let mut index: BTreeMap<usize, usize> = BTreeMap::new();
    for (i, sheet) in sheet_of.iter_mut().enumerate() {
        let r = find(&mut parent, i);
        let k = *index.entry(r).or_insert_with(|| {
            sheets.push(Vec::new());
            sheets.len() - 1
        });
        if let Some(members) = sheets.get_mut(k) {
            members.push(i);
        }
        *sheet = k;
    }
    // Each sheet's own volume: positive where it bounds material from outside, negative a void.
    let volumes: Vec<f64> = if sheets.len() == 1 {
        vec![1.0]
    } else {
        let alone: Vec<SolidPlan> = sheets.iter().map(|s| (vec![s.clone()], 1)).collect();
        let trial = build(&faces, &alone, pool, vtol, pieces, false)?.0;
        let volumes: Vec<f64> = trial
            .solid_ids()
            .map(|s| measure::solid_volume_sign(&trial, s))
            .collect();
        // A sheet thinner on average than a few tolerances, as between two surfaces that cross at
        // a glancing angle, holds no material the tolerance resolves: its volume's sign is
        // rounding. Its thickness is twice its volume over its area.
        let flat: Vec<bool> = trial
            .solid_ids()
            .zip(&volumes)
            .map(|(s, v)| {
                // No sheet of a model's size this thin holds more; most are ruled out unmeasured.
                v.abs() <= THIN * tol::MODEL_SIZE * tol::MODEL_SIZE
                    && 2.0 * measure::solid_volume(&trial, s).abs()
                        <= THIN
                            * trial
                                .solid_faces(s)
                                .into_iter()
                                .map(|f| measure::face_area(&trial, f))
                                .sum::<f64>()
            })
            .collect();
        if flat.iter().any(|&x| x) && !flat.iter().all(|&x| x) {
            let kept = faces
                .into_iter()
                .enumerate()
                .filter(|(i, _)| sheet_of.get(*i).and_then(|&k| flat.get(k)) != Some(&true))
                .map(|(_, f)| f)
                .collect();
            return assemble(kept, pool, vtol, pieces);
        }
        volumes
    };
    // Pieces of one solid: sheets that touch along a piece more than two faces use, or at a
    // vertex both hold.
    let m = sheets.len();
    let mut group: Vec<usize> = (0..m).collect();
    let sheet = |f: usize| sheet_of.get(f).copied();
    for us in all.values() {
        for w in us.windows(2) {
            if let [x, y] = w
                && let (Some(a), Some(c)) = (sheet(x.0), sheet(y.0))
            {
                join(&mut group, a, c);
            }
        }
    }
    let mut at_vertex: BTreeMap<usize, usize> = BTreeMap::new();
    for (f, &own) in faces.iter().zip(&sheet_of) {
        for pg in f.loops.iter().flatten().filter_map(|t| pieces.get(t.piece)) {
            for v in [pg.v0, pg.v1] {
                match at_vertex.get(&v) {
                    Some(&other) => join(&mut group, other, own),
                    None => {
                        at_vertex.insert(v, own);
                    }
                }
            }
        }
    }
    let mut members: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for k in 0..m {
        members.entry(find(&mut group, k)).or_default().push(k);
    }
    // in the roots' order
    let mut solids: Vec<SolidPlan> = Vec::new();
    let mut stray: Vec<usize> = Vec::new();
    for ks in members.values() {
        let (outer, inner): (Vec<usize>, Vec<usize>) =
            ks.iter().partition(|&&k| volumes.get(k).is_some_and(|&v| v > 0.0));
        if outer.is_empty() {
            stray.extend(inner);
            continue;
        }
        let sheet_faces = |k: &usize| sheets.get(*k).cloned();
        let mut plan: Vec<Vec<usize>> = outer.iter().filter_map(sheet_faces).collect();
        plan.extend(inner.iter().filter_map(sheet_faces));
        solids.push((plan, outer.len()));
    }
    // A void touching nothing lies in the smallest solid whose outer sheets hold it.
    let doms: Vec<std::cell::OnceCell<Domain>> = (0..n).map(|_| Default::default()).collect();
    let missing = || Error::Numerical("a sheet names a face that does not exist".into());
    let dom = |i: usize| -> Result<&Domain> {
        let (cell, face) = (doms.get(i).ok_or_else(missing)?, faces.get(i).ok_or_else(missing)?);
        Ok(cell.get_or_init(|| face.domain()))
    };
    // a solid's outer sheets' volumes, each read from its first face's sheet
    let size = |plan: &SolidPlan| -> f64 {
        plan.0
            .iter()
            .take(plan.1)
            .map(|sh| sh.first().and_then(|&f| sheet_of.get(f)).and_then(|&k| volumes.get(k)).copied().unwrap_or(0.0))
            .sum()
    };
    for k in stray {
        let void = sheets.get(k).ok_or_else(missing)?;
        let d = dom(*void.first().ok_or_else(missing)?)?;
        let probe = d
            .interior_point()
            .map(|uv| d.surface.eval(uv.x, uv.y))
            .ok_or_else(|| Error::Numerical("a void's face has no interior point".into()))?;
        let mut holds = Vec::with_capacity(solids.len());
        for plan in &solids {
            let shell: Vec<(&Domain, Aabb)> = plan
                .0
                .iter()
                .take(plan.1)
                .flatten()
                .map(|&f| dom(f).map(|d| (d, super::bounds::face_bbox(d))))
                .collect::<Result<_>>()?;
            holds.push(classify::contains(&shell, probe) == Some(true));
        }
        let host = solids
            .iter()
            .zip(&holds)
            .enumerate()
            .filter(|&(_, (_, &h))| h)
            .min_by(|(_, (a, _)), (_, (b, _))| size(a).total_cmp(&size(b)))
            .map(|(s, _)| s);
        match host.and_then(|s| solids.get_mut(s)) {
            Some(plan) => plan.0.push(void.clone()),
            None => {
                return Err(Error::InvalidResult(vec![
                    "a shell encloses negative volume and lies in no solid".into(),
                ]));
            }
        }
    }
    let (mut b, sides, coedge_of) = build(&faces, &solids, pool, vtol, pieces, true)?;
    for (u, p) in &partners {
        if let (Some(&c), Some(&d)) = (coedge_of.get(u), coedge_of.get(p)) {
            b.pair(c, d);
        }
    }
    for (u, p) in &beside {
        if let (Some(&c), Some(&d)) = (coedge_of.get(u), coedge_of.get(p)) {
            b.set_beside(c, d);
        }
    }
    let issues = check::check_cut(&b, &sides);
    if issues.is_empty() {
        Ok(b)
    } else {
        Err(Error::InvalidResult(
            issues.into_iter().map(|i| i.to_string()).collect(),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{Cylinder, IntersectionCurve, Plane};
    use crate::math::Frame;

    #[test]
    fn a_deviation_a_hair_over_the_tolerance_is_declared_and_one_over_the_cap_refuses() {
        // The square bar's measured 1.3e-7 against an edge held at 1e-7.
        let declared = declared_tolerance(tol::LINEAR, 1.3e-7).unwrap();
        assert!((1.3e-7..=DECLARED_CAP).contains(&declared), "declared {declared:e}");
        // Within the tolerance already: unchanged.
        assert_eq!(declared_tolerance(tol::LINEAR, 0.9e-7).unwrap(), tol::LINEAR);
        // Over the cap: a refusal, not a looser tolerance.
        assert!(declared_tolerance(tol::LINEAR, 6e-7).is_err());
    }

    #[test]
    fn a_trim_on_a_face_a_hair_off_the_curve_deviates_by_that_hair() {
        // The circle of radius 5 about the z axis in z = 0 (a marched curve), and a face that is
        // the plane z = 1.3e-7: the trim along the circle on it is 1.3e-7 from its face throughout.
        let plane = Surface::Plane(Plane { frame: Frame::WORLD });
        let cylinder = Surface::Cylinder(Cylinder { frame: Frame::WORLD, radius: 5.0 });
        let at = |s: f64| Point3::new(5.0 * s.cos(), 5.0 * s.sin(), 0.0);
        let fit = IntersectionCurve::fit_sampled(&at, (0.0, std::f64::consts::TAU), plane, cylinder, true, 16).unwrap();
        let (t0, t1) = fit.approx.domain();
        let curve = Rc::new(Curve::Intersection(Box::new(fit)));
        let face = Surface::Plane(Plane { frame: Frame::new(Point3::new(0.0, 0.0, 1.3e-7), Point3::new(0.0, 0.0, 1.0), Point3::new(1.0, 0.0, 0.0)).unwrap() });
        let trim = Trim {
            piece: 0,
            forward: true,
            curve: Some(curve),
            pole: Point3::new(0.0, 0.0, 0.0),
            t0,
            t1,
            map: UvMap::Projected,
            uv0: Vec2::new(5.0, 0.0),
            uv1: Vec2::new(5.0, 0.0),
            v0: 0,
            v1: 0,
        };
        let dev = trim_deviation(&face, &trim);
        assert!((dev - 1.3e-7).abs() <= 1e-8, "deviation {dev:e}");
    }
}
