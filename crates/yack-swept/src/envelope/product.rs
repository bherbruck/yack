// yack: the swept solid of a body under a steady motion: the boundary of what the motion carries outward, times the motion.
// Adapted from springrep@f2ad60e src/sweep/solid/product.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: written onto yack's kernel types and `yack_boolean::pieces`: checked access in place of
// indexing and `expect`, BTreeMap/BTreeSet for HashMap, upstream's closures over the sheet gathered
// as small functions, `UvMap::Fitted` for its spline pcurve; the product refused through
// `assemble_or_refuse` is declined until yack_boolean has it (see `finish`); tests are new.
//! The swept solid of a body under a steady motion: the boundary of the region the motion carries
//! outward, times the motion, capped by the rest of the body at the start and that region at the
//! end.

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use yack_base::kernel::{Error, Result};
use yack_boolean::pieces::{OutFace, PieceGeom, assemble, assemble_as_cut};
use yack_geom::Curve;
use yack_math::kernel::{Aabb, Point3, Transform, Vec2, Vec3};
use yack_tol as tol;
use yack_topo::Brep;
use yack_topo::FaceName;
use yack_topo::domain::{Domain, Trim, UvMap};

use super::cut::Cut;
use super::orbit;
use super::sheet::{Sheet, Steady};
use super::trim::{self, Reach, pfit::fit_spline};

/// The trims of `loops` moved by `t`, their pieces and vertices renumbered by `piece` and `vertex`,
/// each curve the one `curves` holds for its new piece.
fn moved_loops(
    loops: &[Vec<Trim>],
    t: &Transform,
    piece: &dyn Fn(usize) -> usize,
    vertex: &dyn Fn(usize) -> usize,
    curves: &[Option<Rc<Curve>>],
) -> Vec<Vec<Trim>> {
    loops
        .iter()
        .map(|l| {
            l.iter()
                .map(|tr| {
                    let p = piece(tr.piece);
                    Trim {
                        piece: p,
                        curve: curves.get(p).cloned().flatten(),
                        pole: t.point(tr.pole),
                        v0: vertex(tr.v0),
                        v1: vertex(tr.v1),
                        ..tr.clone()
                    }
                })
                .collect()
        })
        .collect()
}

/// Samples along a curve when looking for where the face it sweeps folds.
const FOLD_SAMPLES: usize = 256;
/// Bisections that pin a fold.
const FOLD_BISECTIONS: usize = 60;

/// Where the face `curve` sweeps over `range` folds: inside the range the motion runs along the
/// curve, so the face's normal, the velocity crossed with the curve's direction, vanishes and turns
/// over, each place pinned by bisection. Past such a place the envelope lies inside the solid.
fn fold_places(motion: &Steady, curve: &Curve, range: (f64, f64)) -> Vec<f64> {
    let n = FOLD_SAMPLES;
    let normal = |t: f64| {
        let (p, d) = curve.d1(t);
        let v = motion.velocity(p);
        (v.cross(d), v.norm() * d.norm())
    };
    let mut last: Option<(f64, Vec3)> = None;
    let mut out = Vec::new();
    // An end may be where the motion runs along the curve: a characteristic curve ends there.
    for k in 1..n {
        let t = range.0 + (range.1 - range.0) * k as f64 / n as f64;
        let (nm, scale) = normal(t);
        if nm.norm() <= 1e-12 * scale { // tol: a normal this short beside the speeds is rounding
            continue;
        }
        if let Some((a, l)) = last
            && l.dot(nm) <= 0.0
        {
            let (mut lo, mut hi) = (a, t);
            for _ in 0..FOLD_BISECTIONS {
                let m = 0.5 * (lo + hi);
                if normal(m).0.dot(l) > 0.0 {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            out.push(0.5 * (lo + hi));
        }
        last = Some((t, nm));
    }
    out
}

/// Whether the face `curve` sweeps over `range` folds.
fn folds(motion: &Steady, curve: &Curve, range: (f64, f64)) -> bool {
    !fold_places(motion, curve, range).is_empty()
}

/// Steps along a curve whose spline pcurve is fitted through the sheet's exact points.
const FIT_POINTS: usize = 32;

/// The solid `cut` sweeps under `motion`, its swept faces named after `feature`: the pieces of face
/// the motion carries outward at the end, the rest at the start, and what the curves between them
/// sweep. With `only`, the solid just those pieces of face sweep instead, each at both ends, which
/// the body at the start is united with.
pub(crate) fn product(
    cut: &Cut,
    motion: &Steady,
    feature: &str,
    only: Option<&[usize]>,
    trim: Option<&Reach>,
) -> Result<Brep> {
    let (pose0, pose1) = (motion.pose0(), motion.pose1());
    let n = cut.pool.len();
    let np = cut.pieces.len();
    // A vertex the motion holds still is one vertex at both ends, and has no path.
    let still: Vec<bool> = cut.pool.iter().map(|&p| motion.holds(p)).collect();
    let is_still = |v: usize| still.get(v).copied().unwrap_or(false);
    let mut pool: Vec<Point3> = cut.pool.iter().map(|&p| pose0.point(p)).collect();
    pool.extend(cut.pool.iter().map(|&p| pose1.point(p)));
    let at1 = |v: usize| if is_still(v) { v } else { v + n };
    // A piece of edge the motion holds still, on a turn's axis, is one edge at both ends and
    // sweeps nothing.
    let held: Vec<bool> = cut
        .pieces
        .iter()
        .map(|pg| {
            is_still(pg.v0)
                && is_still(pg.v1)
                && pg.curve.as_ref().is_none_or(|c| motion.holds(c.eval(0.5 * (pg.range.0 + pg.range.1))))
        })
        .collect();
    let is_held = |p: usize| held.get(p).copied().unwrap_or(false);
    let piece1 = |p: usize| if p < np && is_held(p) { p } else { p + np };
    let mut pieces: Vec<PieceGeom> = Vec::with_capacity(2 * np);
    for (t, end) in [(&pose0, false), (&pose1, true)] {
        for pg in &cut.pieces {
            let shift = |v: usize| if end { at1(v) } else { v };
            pieces.push(PieceGeom {
                curve: pg.curve.as_ref().map(|c| Rc::new(c.transformed(t))),
                range: pg.range,
                v0: shift(pg.v0),
                v1: shift(pg.v1),
                tol: pg.tol,
            });
        }
    }
    let curves: Vec<Option<Rc<Curve>>> = pieces.iter().map(|p| p.curve.clone()).collect();
    let mut faces: Vec<OutFace> = Vec::new();
    // The parts whose sweep is built: those carried outward, or the ones `only` names.
    let swept = |pi: usize| match only {
        None => cut.parts.get(pi).is_some_and(|p| p.front),
        Some(set) => set.contains(&pi),
    };
    for (pi, part) in cut.parts.iter().enumerate() {
        if swept(pi) {
            faces.push(OutFace {
                surface: part.surface.transformed(&pose1),
                reversed: part.reversed,
                names: part.names.clone(),
                loops: moved_loops(&part.loops, &pose1, &piece1, &at1, &curves),
                memo: None,
                side: Some(1),
            });
        }
        if swept(pi) == only.is_some() {
            let face = OutFace {
                surface: part.surface.transformed(&pose0),
                reversed: part.reversed,
                names: part.names.clone(),
                loops: moved_loops(&part.loops, &pose0, &|p| p, &|v| v, &curves),
                memo: None,
                side: Some(0),
            };
            if only.is_some() {
                // A piece swept on its own is closed by its start turned inside out; the turn
                // needs yack_boolean's `OutFace::flip`, which is not public yet.
                return Err(Error::Unsupported("a sweep built piece by piece".into()));
            }
            faces.push(face);
        }
    }
    // Each piece's uses by the parts: which part, and whether its trim runs along the piece.
    let mut uses: BTreeMap<usize, Vec<(usize, bool)>> = BTreeMap::new();
    for (pi, part) in cut.parts.iter().enumerate() {
        for tr in part.loops.iter().flatten() {
            uses.entry(tr.piece).or_default().push((pi, tr.forward));
        }
    }
    // The path of each vertex the swept faces end on, made once and shared by the two faces beside it.
    let mut paths: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let names: BTreeSet<FaceName> = [FaceName::new(feature, FaceName::SIDE)].into();
    // A path is cut at each whole turn of a screw, as a screwed profile's are, so no edge winds
    // round the axis more than once.
    let stops = motion.stops();
    // Where each curve's face folds, on the curve at both ends of the motion.
    let mut fold_at: BTreeMap<usize, Vec<f64>> = BTreeMap::new();
    let mut swept_curves: Vec<(Curve, (f64, f64))> = Vec::new();
    for (&k, us) in &uses {
        let inside: Vec<&(usize, bool)> = us.iter().filter(|u| swept(u.0)).collect();
        if us.len() != 2 || inside.len() != 1 || is_held(k) {
            continue;
        }
        let Some(&&(_, forward)) = inside.first() else { continue };
        let (Some(pg), Some(&whole)) = (cut.pieces.get(k), cut.whole.get(k)) else { continue };
        let Some(curve) = pg.curve.as_ref() else { continue };
        // The piece runs from `a` to `b` with the outward-moving part on its left.
        let (a, b) = if forward { (pg.v0, pg.v1) } else { (pg.v1, pg.v0) };
        let (ta, tb) = if forward { pg.range } else { (pg.range.1, pg.range.0) };
        let placed = curve.transformed(&pose0);
        if let Some(reach) = trim {
            // A fold is a place the reached part begins at exactly only where the curve lies on the
            // body to rounding there; a fitted curve's stray moves it by far more.
            let places: Vec<f64> = fold_places(motion, &placed, pg.range)
                .into_iter()
                .filter(|&t| reach.depth_at_end(placed.eval(t), false).abs() <= 1e-12 * reach.size.max(1.0)) // tol: rounding of the depth
                .collect();
            if !places.is_empty() {
                fold_at.insert(k, places.clone());
                fold_at.insert(k + np, places);
            }
        } else if folds(motion, &placed, pg.range) {
            return Err(Error::Unsupported(
                "a solid sweep whose envelope folds: the motion runs along a curve of the body's outline".into(),
            ));
        }
        let sheet = motion.sheet(&placed, whole, pg.range)?;
        swept_curves.push((placed, pg.range));
        let span = sheet.span;
        let mut path = |v: usize, pieces: &mut Vec<PieceGeom>, pool: &mut Vec<Point3>| -> Result<Vec<usize>> {
            if let Some(ids) = paths.get(&v) {
                return Ok(ids.clone());
            }
            if is_still(v) {
                // A pole of the face, its own: its row of points at the vertex is the vertex.
                pieces.push(PieceGeom { curve: None, range: (0.0, span), v0: v, v1: v, tol: tol::LINEAR });
                return Ok(vec![pieces.len() - 1]);
            }
            let origin = cut.pool.get(v).copied().ok_or_else(|| Error::Numerical("a path from a vertex that is not there".into()))?;
            let curve = Rc::new(motion.path(pose0.point(origin))?);
            let mut ids = Vec::with_capacity(stops.len().saturating_sub(1));
            let mut from = v;
            for (i, w) in stops.windows(2).enumerate() {
                let &[w0, w1] = w else { continue };
                let to = if i + 2 == stops.len() {
                    at1(v)
                } else {
                    pool.push(curve.eval(w1));
                    pool.len() - 1
                };
                pieces.push(PieceGeom { curve: Some(curve.clone()), range: (w0, w1), v0: from, v1: to, tol: tol::LINEAR });
                ids.push(pieces.len() - 1);
                from = to;
            }
            paths.insert(v, ids.clone());
            Ok(ids)
        };
        let pa = path(a, &mut pieces, &mut pool)?;
        let pb = path(b, &mut pieces, &mut pool)?;
        let lp = swept_loop(&sheet, &pieces, &pool, (trim.is_some(), forward), (k, np), (pa.as_slice(), pb.as_slice()), (ta, tb));
        // Material on the left in the parameter plane where the face is not reversed. A small patch
        // in the middle of the face, as the corners of a plane turned past half a turn wind the
        // other way.
        let (sm, tm, ds, dt) = (span / 2.0, (ta + tb) / 2.0, span * 1e-3, (tb - ta) * 1e-3); // tol: a thousandth of the face: a patch in its middle
        let corners = [
            sheet.uv(sm - ds, tm - dt),
            sheet.uv(sm - ds, tm + dt),
            sheet.uv(sm + ds, tm + dt),
            sheet.uv(sm + ds, tm - dt),
        ];
        let area: f64 = corners.iter().zip(corners.iter().cycle().skip(1)).map(|(p, q)| p.cross(*q)).sum();
        faces.push(OutFace { surface: sheet.surface, reversed: area < 0.0, names: names.clone(), loops: vec![lp], memo: None, side: None });
    }
    if let Some(reach) = trim {
        return trim::assemble(faces, pool, pieces, reach, &fold_at);
    }
    // The checker pairs only faces that share no edge, and never a face with itself.
    let mut bounds = Aabb::EMPTY;
    cut.pool.iter().for_each(|&p| bounds.add(p));
    let size = bounds.diagonal();
    let caps: Vec<Domain> =
        faces.iter().filter(|f| f.side.is_some()).map(|f| Domain::new(f.surface.clone(), f.reversed, f.loops.clone())).collect();
    if orbit::crossed(motion, &swept_curves, size) || orbit::pierced(motion, &swept_curves, &caps)? {
        return Err(Error::InvalidResult(vec![
            "a face a curve sweeps passes through itself, another such face or an end of the sweep".into(),
        ]));
    }
    let vtol = vec![tol::LINEAR; pool.len()];
    assemble(faces, &pool, &vtol, &pieces)
}

/// The loop of the face a curve's piece sweeps: the piece at the start, the path of its end, the
/// piece at the end run back, and the path of its start run back. `ids` are the paths' pieces at the
/// ends `b` and `a`; `(ta, tb)` the piece's parameters there.
fn swept_loop(
    sheet: &Sheet,
    pieces: &[PieceGeom],
    pool: &[Point3],
    (trimmed, forward): (bool, bool),
    (k, np): (usize, usize),
    (pa, pb): (&[usize], &[usize]),
    (ta, tb): (f64, f64),
) -> Vec<Trim> {
    let span = sheet.span;
    // Where the faces are trimmed, a curve whose pcurve would be projected gets the spline through
    // its exact points in the sheet's parameters instead: a sheet that folds nearly drops rank
    // near the fold, and a projection there lands on the wrong foot.
    let exact = |pg: &PieceGeom, uv: &dyn Fn(f64) -> Vec2| -> UvMap {
        let Some(c) = pg.curve.as_ref().filter(|_| trimmed) else { return UvMap::Projected };
        let pts: Vec<Vec2> = (0..=FIT_POINTS)
            .map(|i| uv(pg.range.0 + (pg.range.1 - pg.range.0) * i as f64 / FIT_POINTS as f64))
            .collect();
        match fit_spline(&sheet.surface, c, pg.range, &pts) {
            Some(sp) => UvMap::Fitted(Rc::new(sp)),
            None => UvMap::Projected,
        }
    };
    let pole_of = |pg: &PieceGeom| pool.get(pg.v0).copied().unwrap_or(Point3::ZERO);
    let cap = |piece: usize, s: f64, from: f64, to: f64, fwd: bool| -> Option<Trim> {
        let pg = pieces.get(piece)?;
        Some(Trim {
            piece,
            forward: fwd,
            curve: pg.curve.clone(),
            pole: pole_of(pg),
            t0: from,
            t1: to,
            map: if sheet.affine {
                UvMap::Affine { origin: sheet.uv(s, 0.0), dir: sheet.across }
            } else {
                exact(pg, &|t| sheet.uv(s, t))
            },
            uv0: sheet.uv(s, from),
            uv1: sheet.uv(s, to),
            v0: if fwd { pg.v0 } else { pg.v1 },
            v1: if fwd { pg.v1 } else { pg.v0 },
        })
    };
    let side = |ids: &[usize], t: f64, up: bool| -> Vec<Trim> {
        let mut trims: Vec<Trim> = ids
            .iter()
            .filter_map(|&piece| {
                let pg = pieces.get(piece)?;
                let (s0, s1) = if up { pg.range } else { (pg.range.1, pg.range.0) };
                Some(Trim {
                    piece,
                    forward: up,
                    curve: pg.curve.clone(),
                    pole: pole_of(pg),
                    t0: s0,
                    t1: s1,
                    // A pole has no curve to project: its row of parameters is the straight one
                    // between the row's ends, a single point on a plane.
                    map: if pg.curve.is_none() && !sheet.along_affine {
                        UvMap::Affine { origin: sheet.uv(0.0, t), dir: (sheet.uv(span, t) - sheet.uv(0.0, t)) / span }
                    } else if !sheet.along_affine {
                        exact(pg, &|x| sheet.uv(x, t))
                    } else {
                        UvMap::Affine { origin: sheet.uv(0.0, t), dir: sheet.along }
                    },
                    uv0: sheet.uv(s0, t),
                    uv1: sheet.uv(s1, t),
                    v0: if up { pg.v0 } else { pg.v1 },
                    v1: if up { pg.v1 } else { pg.v0 },
                })
            })
            .collect();
        if !up {
            trims.reverse();
        }
        trims
    };
    let mut lp: Vec<Trim> = cap(k, 0.0, ta, tb, forward).into_iter().collect();
    lp.extend(side(pb, tb, true));
    lp.extend(cap(k + np, span, tb, ta, !forward));
    lp.extend(side(pa, ta, false));
    lp
}

/// Whether a face some curve of `cut` sweeps under `motion` folds.
pub(crate) fn folded(cut: &Cut, motion: &Steady) -> bool {
    let pose0 = motion.pose0();
    let mut uses: BTreeMap<usize, Vec<bool>> = BTreeMap::new();
    for part in &cut.parts {
        for tr in part.loops.iter().flatten() {
            uses.entry(tr.piece).or_default().push(part.front);
        }
    }
    uses.iter().any(|(&k, fronts)| {
        let Some(pg) = cut.pieces.get(k) else { return false };
        let at = |v: usize| cut.pool.get(v).copied();
        // A piece the motion holds still, on a turn's axis, sweeps nothing.
        let still = at(pg.v0).is_some_and(|p| motion.holds(p))
            && at(pg.v1).is_some_and(|p| motion.holds(p))
            && pg.curve.as_ref().is_none_or(|c| motion.holds(c.eval(0.5 * (pg.range.0 + pg.range.1))));
        matches!(fronts.as_slice(), [x, y] if x != y)
            && !still
            && pg.curve.as_ref().is_some_and(|c| folds(motion, &c.transformed(&pose0), pg.range))
    })
}

/// The body where the motion starts, its faces cut along their characteristic curves, so each piece
/// of face a part's sweep starts from is a face of it.
pub(crate) fn start(cut: &Cut, motion: &Steady) -> Result<Brep> {
    let pose0 = motion.pose0();
    let pool: Vec<Point3> = cut.pool.iter().map(|&p| pose0.point(p)).collect();
    let pieces: Vec<PieceGeom> = cut
        .pieces
        .iter()
        .map(|pg| PieceGeom { curve: pg.curve.as_ref().map(|c| Rc::new(c.transformed(&pose0))), ..pg.clone() })
        .collect();
    let curves: Vec<Option<Rc<Curve>>> = pieces.iter().map(|p| p.curve.clone()).collect();
    let faces = cut
        .parts
        .iter()
        .map(|part| OutFace {
            surface: part.surface.transformed(&pose0),
            reversed: part.reversed,
            names: part.names.clone(),
            loops: moved_loops(&part.loops, &pose0, &|p| p, &|v| v, &curves),
            memo: None,
            side: Some(0),
        })
        .collect();
    let vtol = vec![tol::LINEAR; pool.len()];
    assemble_as_cut(faces, &pool, &vtol, &pieces)
}
