// yack: a sweep's faces trimmed to the swept solid: where the envelope folds, parts of the faces lie inside the solid (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/trim.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: written against yack-boolean's `pieces` module (`OutFace`, `PieceGeom`, `assemble`); yack's kernel paths; BTreeMap
//   for HashMap; every read checked (no indexing, no expect); a spline pcurve is a `NurbsCurve` (yack's `UvMap::Fitted`); the
//   test-only plain-search hook dropped; split over `search.rs` and `runs.rs` for the file size limit; `// tol:` marks.
//! A sweep's faces trimmed to the swept solid (doc/design.md, "Sweeps of solids", "Folds"): where
//! the envelope folds, or the sweep runs into itself, parts of the faces built from the body's
//! curves lie inside the solid. Each face keeps what the moving body never reaches into, found in
//! the face's own parameter plane (Peternell, Pottmann, Steiner and Zhao 2005; Seong, Elber and Kim
//! 2006): the curves where that begins are found on a grid as a contour, each one where two faces
//! cross, shared by the two, and the faces are sewn once along them.

pub(crate) mod brent;
pub(crate) mod contour;
pub(crate) mod pfit;
pub(crate) mod reach;
pub(crate) mod restrict;
pub(crate) mod section;
mod runs;
mod search;

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use yack_base::kernel::{Error, Result};
use yack_boolean::pieces::{OutFace, PieceGeom, assemble as sew_assemble};
use yack_math::kernel::{Point3, Vec2};
use yack_tol as tol;
use yack_topo::Brep;
use yack_topo::domain::{Domain, Trim, UvMap};

use super::grazing::fit_exact;
use super::moving::graph::{self, Link};

pub(crate) use reach::Reach;

use pfit::fit_spline;
use runs::{along, along_uv, cut_runs, densify, middle, near, own_pcurve, partner_place, projected};
use search::search;

/// A stretch of an input piece after it is cut where the body begins to reach into it.
#[derive(Clone, Debug)]
struct Sub {
    range: (f64, f64),
    piece: usize,
    v0: usize,
    v1: usize,
    held: bool,
}

/// A curve across a face where the reached part of it begins: its points in the face's plane,
/// and the vertices it runs between.
#[derive(Clone, Debug)]
struct Run {
    uvs: Vec<Vec2>,
    ends: (usize, usize),
}

/// A face being trimmed.
struct Work {
    face: OutFace,
    dom: Domain,
    /// The face's loops, each trim cut where its piece was: the trim and whether it is reached.
    bounds: Vec<Vec<(Trim, bool)>>,
    /// The vertices on its boundary where the reached part begins, and their parameters.
    marks: Vec<(usize, Vec2)>,
    runs: Vec<Run>,
    /// A cell of the grid the face was searched on.
    cell: Vec2,
    /// Whether the body reaches all of it, none of it, or some.
    state: State,
}

/// For each run, by face and run, the piece it is, whether it runs along the piece, and the map of
/// its trim on its face.
type Made = BTreeMap<(usize, usize), (usize, bool, UvMap)>;

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    None,
    All,
    Some,
}

fn missing(what: &str) -> Error {
    Error::Numerical(format!("a swept face's trim refers to a {what} that is not there"))
}

/// The solid the faces bound once each is trimmed to what `reach` does not reach into: `faces`
/// on `pieces` between the vertices of `pool`, which bound the whole swept solid where nothing
/// folds or overlaps.
pub(crate) fn assemble(
    faces: Vec<OutFace>,
    mut pool: Vec<Point3>,
    mut pieces: Vec<PieceGeom>,
    reach: &Reach,
    folds: &BTreeMap<usize, Vec<f64>>,
) -> Result<Brep> {
    let size = reach.size;
    let used: BTreeSet<usize> = faces.iter().flat_map(|f| f.loops.iter().flatten().map(|t| t.piece)).collect();
    let mut subs: BTreeMap<usize, Vec<Sub>> = BTreeMap::new();
    for &k in &used {
        let at = folds.get(&k).map_or(&[] as &[f64], Vec::as_slice);
        subs.insert(k, split(&mut pool, &mut pieces, k, reach, at)?);
    }
    let mut works: Vec<Work> = Vec::with_capacity(faces.len());
    for face in faces {
        works.push(search(face, &subs, &mut pool, reach)?);
    }
    // Every vertex where a run may end, cut into each run it lies on.
    let marks: Vec<usize> = {
        let mut m: BTreeSet<usize> = BTreeSet::new();
        for w in &works {
            for r in &w.runs {
                m.insert(r.ends.0);
                m.insert(r.ends.1);
            }
            for (v, _) in &w.marks {
                m.insert(*v);
            }
        }
        m.into_iter().collect()
    };
    for w in &mut works {
        for k in 0..w.runs.len() {
            let Some(run) = w.runs.get(k) else { continue };
            let uvs = densify(w, run, reach);
            if let Some(slot) = w.runs.get_mut(k) {
                slot.uvs = uvs;
            }
        }
        cut_runs(w, &marks, &pool, reach, size);
    }
    let partner = partners(&works)?;
    let made = shared(&works, &partner, &pool, &mut pieces, reach, folds)?;
    let mut out: Vec<OutFace> = Vec::new();
    for (w, work) in works.iter().enumerate() {
        match work.state {
            State::All => continue,
            State::None => {
                let mut face = work.face.clone();
                face.loops = work.bounds.iter().map(|l| l.iter().map(|(t, _)| t.clone()).collect()).collect();
                out.push(face);
            }
            State::Some => out.extend(rebuild(work, w, &made, &pieces, &pool, reach)?),
        }
    }
    let vtol = vec![tol::LINEAR; pool.len()];
    sew_assemble(out, &pool, &vtol, &pieces)
}

/// Each run (face, run) and the run it is one curve with: of another face, or of the same face
/// elsewhere, between the same two vertices and nearest it there.
fn partners(works: &[Work]) -> Result<BTreeMap<(usize, usize), (usize, usize)>> {
    let found: Vec<(usize, usize)> =
        works.iter().enumerate().flat_map(|(w, work)| (0..work.runs.len()).map(move |r| (w, r))).collect();
    let run_of = |(w, r): (usize, usize)| works.get(w).and_then(|work| work.runs.get(r).map(|run| (work, run)));
    let mut partner: BTreeMap<(usize, usize), (usize, usize)> = BTreeMap::new();
    for (i, &first) in found.iter().enumerate() {
        if partner.contains_key(&first) {
            continue;
        }
        let (work_a, a) = run_of(first).ok_or_else(|| missing("run"))?;
        let mid = middle(work_a, a);
        let mut best: Option<((usize, usize), f64)> = None;
        for &other in found.iter().skip(i + 1) {
            if partner.contains_key(&other) {
                continue;
            }
            let (work_b, b) = run_of(other).ok_or_else(|| missing("run"))?;
            if a.ends != b.ends && a.ends != (b.ends.1, b.ends.0) {
                continue;
            }
            let d = near(work_b, b, mid);
            if best.is_none_or(|x| d < x.1) {
                best = Some((other, d));
            }
        }
        match best {
            Some((other, d)) if d <= 0.25 => { // tol: lengths of the polyline's segment, the same curve
                partner.insert(first, other);
                partner.insert(other, first);
            }
            _ => {
                return Err(Error::Numerical(
                    "a curve where a swept face meets the swept solid's inside has no face across it".into(),
                ));
            }
        }
    }
    Ok(partner)
}

/// The piece of the result each pair of partner runs is, fitted once through the exact points of
/// one of them, and the map of each run's trim on its face: the spline through the run's points.
fn shared(
    works: &[Work],
    partner: &BTreeMap<(usize, usize), (usize, usize)>,
    pool: &[Point3],
    pieces: &mut Vec<PieceGeom>,
    reach: &Reach,
    folds: &BTreeMap<usize, Vec<f64>>,
) -> Result<Made> {
    let mut made: Made = BTreeMap::new();
    for (&(wa, ra), &(wb, rb)) in partner {
        if made.contains_key(&(wa, ra)) {
            continue;
        }
        let work_run = |w: usize, r: usize| works.get(w).and_then(|work| work.runs.get(r).map(|run| (work, run)));
        // The curve is found on the run whose face crosses the body where the motion starts or
        // stops, if either does: there it is where the body's own depth changes sign, a smooth
        // function, and the reach, whose depth rises only with the square of the distance where
        // the two faces nearly touch, is not needed.
        let (span0, span1) = reach.span();
        let exact = !folds.is_empty();
        let near_end = |w: usize, r: usize| -> Option<bool> {
            if !exact {
                return None;
            }
            let (work, run) = work_run(w, r)?;
            let t = partner_place(work, run, reach)?;
            let eps = 1e-9 * (span1 - span0); // tol: a parameter, the motion's own end
            if t <= span0 + eps {
                Some(false)
            } else if t >= span1 - eps {
                Some(true)
            } else {
                None
            }
        };
        let (fw, fr, end) = match (near_end(wa, ra), near_end(wb, rb)) {
            (Some(e), _) => (wa, ra, Some(e)),
            (None, Some(e)) => (wb, rb, Some(e)),
            _ => (wa, ra, None),
        };
        let g = move |p: Point3| match end {
            Some(e) => reach.depth_at_end(p, e),
            None => reach.deepest(p) - reach.hair,
        };
        let (fwork, a) = work_run(fw, fr).ok_or_else(|| missing("run"))?;
        let ends = (*pool.get(a.ends.0).ok_or_else(|| missing("vertex"))?, *pool.get(a.ends.1).ok_or_else(|| missing("vertex"))?);
        // The run's ends on the face lie on the fitted curves of the boundary, which may stray from
        // the exact ones by their fit: the difference is spread along the run.
        // Each end's point found on the curve, unless it strays from the vertex further than the
        // vertex may lie from it: at an end on a fold the function the curve is found by vanishes
        // to second order, and the point found right at the end is the hair's, not the curve's.
        let end_gap = |f: f64, v: Point3| {
            let p = along(fwork, a, f, &g);
            if p.dist(v) <= 1e-6 * reach.size.max(1.0) { // tol: relative, the vertex is the curve's end
                v - p
            } else {
                v - along(fwork, a, f, &|_| 0.0)
            }
        };
        let gaps = (end_gap(0.0, ends.0), end_gap(1.0, ends.1));
        let at = |s: f64| along(fwork, a, s, &g) + gaps.0 * (1.0 - s) + gaps.1 * s;
        let (curve, range) = fit_exact(&at, (0.0, 1.0), ends, reach.size)?;
        let curve = Rc::new(curve);
        pieces.push(PieceGeom { curve: Some(curve.clone()), range, v0: a.ends.0, v1: a.ends.1, tol: tol::LINEAR });
        let id = pieces.len() - 1;
        for (w, r) in [(wa, ra), (wb, rb)] {
            let (work, run) = work_run(w, r).ok_or_else(|| missing("run"))?;
            let forward = run.ends == a.ends;
            let face = &work.face.surface;
            let mut pts = if (w, r) == (fw, fr) {
                // The fitted run's own exact points, moved onto the curve as it was found.
                let n = (2 * run.uvs.len()).max(64);
                let mut pts: Vec<Vec2> = (0..=n).map(|k| along_uv(work, run, k as f64 / n as f64, &g)).collect();
                if let (Some(first), Some(slot)) = (run.uvs.first(), pts.first_mut()) {
                    *slot = *first;
                }
                if let (Some(last), Some(slot)) = (run.uvs.last(), pts.last_mut()) {
                    *slot = *last;
                }
                pts
            } else {
                run.uvs.clone()
            };
            if !forward {
                pts.reverse();
            }
            let fitted = if (w, r) == (fw, fr) {
                fit_spline(face, &curve, range, &pts)
            } else {
                projected(face, &curve, range, &pts).or_else(|| fit_spline(face, &curve, range, &pts))
            };
            let map = match fitted {
                Some(s) => UvMap::Fitted(Rc::new(s)),
                None => {
                    let (sp, off) = own_pcurve(face, &pts, &curve, range)?;
                    if let Some(pg) = pieces.get_mut(id) {
                        pg.tol = pg.tol.max(2.0 * off);
                    }
                    UvMap::Fitted(Rc::new(sp))
                }
            };
            made.insert((w, r), (id, forward, map));
        }
    }
    Ok(made)
}

/// Cuts piece `k` where the body begins to reach into it, adding the vertices there to `pool`
/// and the stretches between to `pieces`: its stretches in order, each reached or not.
fn split(pool: &mut Vec<Point3>, pieces: &mut Vec<PieceGeom>, k: usize, reach: &Reach, folds: &[f64]) -> Result<Vec<Sub>> {
    let pg = pieces.get(k).cloned().ok_or_else(|| missing("piece"))?;
    let whole = |held| vec![Sub { range: pg.range, piece: k, v0: pg.v0, v1: pg.v1, held }];
    let Some(curve) = pg.curve.clone() else {
        let at = pool.get(pg.v0).ok_or_else(|| missing("vertex"))?;
        return Ok(whole(reach.holds(*at)));
    };
    let n = 64;
    let (a, b) = pg.range;
    let ts: Vec<f64> = (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect();
    let hs: Vec<bool> = ts.iter().map(|&t| reach.holds(curve.eval(t))).collect();
    let mut cuts: Vec<f64> = Vec::new();
    for (tw, hw) in ts.windows(2).zip(hs.windows(2)) {
        let ([t0, t1], [h0, h1]) = (tw, hw) else { continue };
        if h0 != h1 {
            let (mut lo, mut hi) = (*t0, *t1);
            for _ in 0..60 {
                let m = 0.5 * (lo + hi);
                if reach.holds(curve.eval(m)) == *h0 {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            // Where the piece's swept face folds, the reached part begins exactly at the fold, and
            // the reach, whose depth rises only with a power of the distance there, finds it a
            // little off.
            let t = 0.5 * (lo + hi);
            let near = folds
                .iter()
                .copied()
                .filter(|&f| (f - t).abs() <= 1e-3 * (b - a)) // tol: a thousandth of the piece, a fold's own place
                .min_by(|x, y| (x - t).abs().total_cmp(&(y - t).abs()));
            cuts.push(near.unwrap_or(t));
        }
    }
    let first_held = hs.first().copied().unwrap_or(false);
    if cuts.is_empty() {
        return Ok(whole(first_held));
    }
    let mut out = Vec::with_capacity(cuts.len() + 1);
    let mut from = (a, pg.v0);
    let mut held = first_held;
    for (i, &t) in cuts.iter().chain(std::iter::once(&b)).enumerate() {
        let to = if i == cuts.len() {
            pg.v1
        } else {
            pool.push(curve.eval(t));
            pool.len() - 1
        };
        pieces.push(PieceGeom { curve: Some(curve.clone()), range: (from.0, t), v0: from.1, v1: to, tol: pg.tol });
        out.push(Sub { range: (from.0, t), piece: pieces.len() - 1, v0: from.1, v1: to, held });
        from = (t, to);
        held = !held;
    }
    Ok(out)
}

/// The faces `work` is trimmed to: each region of its plane between its boundary and its runs
/// that the body does not reach into.
fn rebuild(work: &Work, w: usize, made: &Made, pieces: &[PieceGeom], pool: &[Point3], reach: &Reach) -> Result<Vec<OutFace>> {
    let s = &work.face.surface;
    let mut nodes: Vec<Vec2> = Vec::new();
    let mut ids: Vec<usize> = Vec::new();
    let unit = |q: Vec2| Vec2::new(q.x / work.cell.x, q.y / work.cell.y);
    let node = |p: Vec2, id: usize, nodes: &mut Vec<Vec2>, ids: &mut Vec<usize>| -> usize {
        if let Some(k) = (0..nodes.len()).find(|&k| {
            ids.get(k) == Some(&id) && nodes.get(k).is_some_and(|&n| unit(n - p).norm() <= 1e-3) // tol: a thousandth of a cell, one node
        }) {
            return k;
        }
        nodes.push(p);
        ids.push(id);
        nodes.len() - 1
    };
    let point = |nodes: &[Vec2], k: usize| nodes.get(k).copied().unwrap_or(Vec2::ZERO);
    // What each link stands for: a stretch of the boundary, or a run.
    enum Stands {
        Bound(Trim),
        Run(usize),
    }
    let mut links: Vec<Link> = Vec::new();
    let mut stands: Vec<Stands> = Vec::new();
    for l in &work.bounds {
        for (tr, _) in l {
            let a = node(tr.uv0, tr.v0, &mut nodes, &mut ids);
            let b = node(tr.uv1, tr.v1, &mut nodes, &mut ids);
            let mut pts = tr.polyline(s, tr.steps());
            if let Some(slot) = pts.first_mut() {
                *slot = point(&nodes, a);
            }
            if let Some(slot) = pts.last_mut() {
                *slot = point(&nodes, b);
            }
            links.push(Link { a, b, pts });
            stands.push(Stands::Bound(tr.clone()));
        }
    }
    for (r, run) in work.runs.iter().enumerate() {
        let (Some(&u0), Some(&u1)) = (run.uvs.first(), run.uvs.last()) else { continue };
        let a = node(u0, run.ends.0, &mut nodes, &mut ids);
        let b = node(u1, run.ends.1, &mut nodes, &mut ids);
        let mut pts = run.uvs.clone();
        if let Some(slot) = pts.first_mut() {
            *slot = point(&nodes, a);
        }
        if let Some(slot) = pts.last_mut() {
            *slot = point(&nodes, b);
        }
        links.push(Link { a, b, pts });
        stands.push(Stands::Run(r));
    }
    let reach_len = 1e-3 * work.cell.x.min(work.cell.y); // tol: a thousandth of a cell, the graph's reach
    let regions = graph::regions(&nodes, &links, reach_len)?;
    let mut out = Vec::new();
    for region in &regions {
        let Some(at) = graph::inside(&links, region, reach_len) else {
            return Err(Error::Numerical("a trimmed piece of a swept face has no inside".into()));
        };
        if contour::held(s, reach, at) {
            continue;
        }
        let mut loops = Vec::with_capacity(region.loops.len());
        for lp in &region.loops {
            let mut trims = Vec::with_capacity(lp.len());
            for &(k, dir) in lp {
                let tr = match stands.get(k).ok_or_else(|| missing("link"))? {
                    Stands::Bound(tr) => tr.clone(),
                    Stands::Run(r) => {
                        let (piece, forward, map) = made.get(&(w, *r)).ok_or_else(|| missing("run"))?;
                        let pg = pieces.get(*piece).ok_or_else(|| missing("piece"))?;
                        let run = work.runs.get(*r).ok_or_else(|| missing("run"))?;
                        let link = links.get(k).ok_or_else(|| missing("link"))?;
                        let (t0, t1) = if *forward { (pg.range.0, pg.range.1) } else { (pg.range.1, pg.range.0) };
                        Trim {
                            piece: *piece,
                            forward: *forward,
                            curve: pg.curve.clone(),
                            pole: pool.get(run.ends.0).copied().ok_or_else(|| missing("vertex"))?,
                            t0,
                            t1,
                            map: map.clone(),
                            uv0: link.pts.first().copied().unwrap_or(Vec2::ZERO),
                            uv1: link.pts.last().copied().unwrap_or(Vec2::ZERO),
                            v0: run.ends.0,
                            v1: run.ends.1,
                        }
                    }
                };
                trims.push(if dir { tr } else { tr.reversed() });
            }
            // Loops run counter-clockwise in the plane on a face that is not reversed.
            if work.face.reversed {
                trims.reverse();
                for t in &mut trims {
                    *t = t.reversed();
                }
            }
            loops.push(trims);
        }
        // The face lies on one part of a sheet that folds or runs into itself, which is all its
        // surface is: past the fold or across the self-crossing a point of it has another foot.
        let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for &(k, _) in region.loops.iter().flatten() {
            for p in links.get(k).map_or(&[][..], |l| l.pts.as_slice()) {
                lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
                hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
            }
        }
        let pad = work.cell * 0.5;
        let surface = restrict::restricted(s, lo - pad, hi + pad).unwrap_or_else(|| s.clone());
        out.push(OutFace {
            surface,
            reversed: work.face.reversed,
            names: work.face.names.clone(),
            loops,
            memo: None,
            side: work.face.side,
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use yack_build::primitive;
    use yack_geom::{Curve, Line};
    use yack_math::kernel::{Frame, Vec3};

    use super::*;
    use crate::envelope::motion::Motion;

    /// A ball of radius 1 slid 4 along x sweeps a capsule. The line y = 0.5 (z = 0) from x = -3 to 7 enters the capsule
    /// at x = -sqrt(3)/2 and leaves it at 4 + sqrt(3)/2: `split` cuts it there, into three stretches, the middle one reached.
    #[test]
    fn a_piece_is_cut_where_the_swept_solid_begins_and_ends() {
        let ball = primitive::sphere(&Frame::WORLD, 1.0, "b").unwrap();
        let motion = Motion::Slide(Vec3::new(4.0, 0.0, 0.0));
        let reach = Reach::new(&ball, &motion, (0.0, 1.0)).unwrap();
        let line = Rc::new(Curve::Line(Line { origin: Vec3::new(-3.0, 0.5, 0.0), dir: Vec3::new(1.0, 0.0, 0.0) }));
        let mut pool = vec![Vec3::new(-3.0, 0.5, 0.0), Vec3::new(7.0, 0.5, 0.0)];
        let mut pieces = vec![PieceGeom { curve: Some(line), range: (0.0, 10.0), v0: 0, v1: 1, tol: tol::LINEAR }];
        let subs = split(&mut pool, &mut pieces, 0, &reach, &[]).unwrap();
        assert_eq!(subs.len(), 3);
        let half = 0.75f64.sqrt();
        // The curve's parameter is x + 3: the cuts at x = -half and 4 + half.
        let want = [3.0 - half, 7.0 + half];
        assert!((subs[0].range.1 - want[0]).abs() < 1e-8 && (subs[1].range.1 - want[1]).abs() < 1e-8, "{:?}", subs.iter().map(|s| s.range).collect::<Vec<_>>());
        assert_eq!(subs.iter().map(|s| s.held).collect::<Vec<_>>(), vec![false, true, false]);
        // The stretches join: each starts where the one before ends, on vertices of the pool.
        assert_eq!((subs[0].v0, subs[2].v1), (0, 1));
        assert_eq!(subs[0].v1, subs[1].v0);
        assert_eq!(subs[1].v1, subs[2].v0);
        assert_eq!(pool.len(), 4);
        assert!((pool[2].x + half).abs() < 1e-8 && (pool[3].x - (4.0 + half)).abs() < 1e-8);
        // A piece the body never reaches is one stretch, not held.
        let far = Rc::new(Curve::Line(Line { origin: Vec3::new(-3.0, 5.0, 0.0), dir: Vec3::new(1.0, 0.0, 0.0) }));
        pool.push(Vec3::new(-3.0, 5.0, 0.0));
        pool.push(Vec3::new(7.0, 5.0, 0.0));
        pieces.push(PieceGeom { curve: Some(far), range: (0.0, 10.0), v0: 4, v1: 5, tol: tol::LINEAR });
        let last = pieces.len() - 1;
        let subs = split(&mut pool, &mut pieces, last, &reach, &[]).unwrap();
        assert_eq!(subs.len(), 1);
        assert!(!subs[0].held);
    }

    #[test]
    fn no_faces_assemble_to_no_solid() {
        let ball = primitive::sphere(&Frame::WORLD, 1.0, "b").unwrap();
        let motion = Motion::Slide(Vec3::new(4.0, 0.0, 0.0));
        let reach = Reach::new(&ball, &motion, (0.0, 1.0)).unwrap();
        let solid = assemble(Vec::new(), Vec::new(), Vec::new(), &reach, &BTreeMap::new()).unwrap();
        assert_eq!(solid.face_ids().count(), 0);
    }
}
