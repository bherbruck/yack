// yack: a face cut where its pieces were, and the runs across it where the reached part begins (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/trim.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: split from trim.rs for the file size limit; yack's kernel paths; BTreeMap for HashMap; every read checked (no
//   indexing, no expect); `// tol:` marks.
//! A face cut where the body begins to reach into its boundary, and the curves across it where the
//! reached part of it begins, found on a grid of the face's parameters as a contour.

use std::collections::BTreeMap;

use yack_base::kernel::{Error, Result};
use yack_boolean::pieces::OutFace;
use yack_geom::Surface;
use yack_math::kernel::{Point3, Vec2};
use yack_topo::domain::{Domain, Trim};

use super::contour::{self, Chain, Grid};
use super::reach::Reach;
use super::{Run, State, Sub, Work};

/// The trim `tr` of `s` cut where its piece was: each stretch and whether it is reached.
pub(super) fn cut_trim(s: &Surface, tr: &Trim, subs: &[Sub]) -> Vec<(Trim, bool)> {
    if let [only] = subs {
        return vec![(Trim { piece: only.piece, ..tr.clone() }, only.held)];
    }
    let n = 64;
    let poly = tr.polyline(s, n);
    let uv_at = |t: f64| {
        // The polyline's point nearest in parameter is the hint a periodic parameter continues
        // from.
        let f = ((t - tr.t0) / (tr.t1 - tr.t0)).clamp(0.0, 1.0);
        let j = (f * n as f64).round() as usize;
        tr.uv(s, t, poly.get(j.min(n)).copied().unwrap_or(tr.uv0))
    };
    let forward = tr.t1 >= tr.t0;
    let mut out: Vec<(Trim, bool)> = subs
        .iter()
        .map(|sub| {
            let (t0, t1, v0, v1) =
                if forward { (sub.range.0, sub.range.1, sub.v0, sub.v1) } else { (sub.range.1, sub.range.0, sub.v1, sub.v0) };
            let uv0 = if t0 == tr.t0 { tr.uv0 } else { uv_at(t0) };
            let uv1 = if t1 == tr.t1 { tr.uv1 } else { uv_at(t1) };
            (Trim { piece: sub.piece, t0, t1, uv0, uv1, v0, v1, ..tr.clone() }, sub.held)
        })
        .collect();
    if !forward {
        out.reverse();
    }
    out
}

/// Cells of a face's grid along its longer side.
const CELLS: f64 = 96.0;

/// Face `face` cut where its pieces were, and the runs across it where the reached part begins.
pub(super) fn search(face: OutFace, subs: &BTreeMap<usize, Vec<Sub>>, pool: &mut Vec<Point3>, reach: &Reach) -> Result<Work> {
    let s = face.surface.clone();
    let mut bounds: Vec<Vec<(Trim, bool)>> = Vec::with_capacity(face.loops.len());
    for l in &face.loops {
        let mut cut = Vec::new();
        for tr in l {
            let stretches = subs.get(&tr.piece).ok_or_else(|| Error::Numerical("a trim names a piece that was never cut".into()))?;
            cut.extend(cut_trim(&s, tr, stretches));
        }
        bounds.push(cut);
    }
    let dom = Domain::new(s.clone(), face.reversed, face.loops.clone());
    let mut marks: Vec<(usize, Vec2)> = Vec::new();
    for l in &bounds {
        for k in 0..l.len() {
            if held_differs(l, k)
                && let Some((next, _)) = l.get((k + 1) % l.len())
            {
                marks.push((next.v0, next.uv0));
            }
        }
    }
    // The grid: a cell beyond the face's box each way, so every curve that crosses the face
    // leaves the grid outside it.
    let (lo, hi) = (dom.lo, dom.hi);
    let mid = (lo + hi) * 0.5;
    let length = |a: Vec2, b: Vec2| {
        (0..16)
            .map(|k| {
                let (p, q) = (a.lerp(b, k as f64 / 16.0), a.lerp(b, (k + 1) as f64 / 16.0));
                s.eval(p.x, p.y).dist(s.eval(q.x, q.y))
            })
            .sum::<f64>()
    };
    let lu = length(Vec2::new(lo.x, mid.y), Vec2::new(hi.x, mid.y)).max(f64::MIN_POSITIVE);
    let lv = length(Vec2::new(mid.x, lo.y), Vec2::new(mid.x, hi.y)).max(f64::MIN_POSITIVE);
    let longest = lu.max(lv);
    let nu = ((CELLS * lu / longest).ceil() as usize).max(8);
    let nv = ((CELLS * lv / longest).ceil() as usize).max(8);
    let cell = Vec2::new((hi.x - lo.x) / nu as f64, (hi.y - lo.y) / nv as f64);
    let grid = Grid { lo: lo - cell, hi: hi + cell, n: (nu + 2, nv + 2) };
    let (chains, vals) = contour::chains(&s, reach, grid);
    let all_bound = bounds.iter().flatten().all(|(_, h)| *h);
    let none_bound = !bounds.iter().flatten().any(|(_, h)| *h);
    let inside_nodes: Vec<bool> = {
        let (nx, ny) = grid.n;
        (0..=nx)
            .flat_map(|i| (0..=ny).map(move |j| (i, j)))
            .map(|(i, j)| {
                let uv = Vec2::new(
                    grid.lo.x + (grid.hi.x - grid.lo.x) * i as f64 / nx as f64,
                    grid.lo.y + (grid.hi.y - grid.lo.y) * j as f64 / ny as f64,
                );
                dom.winding(uv) != 0
            })
            .collect()
    };
    let held_inside = vals.iter().zip(&inside_nodes).any(|(&v, &i)| v && i);
    let free_inside = vals.iter().zip(&inside_nodes).any(|(&v, &i)| !v && i);
    let mut work = Work { face, dom, bounds, marks, runs: Vec::new(), cell, state: State::Some };
    if work.marks.is_empty() && none_bound && !held_inside {
        work.state = State::None;
        return Ok(work);
    }
    if work.marks.is_empty() && all_bound && !free_inside {
        work.state = State::All;
        return Ok(work);
    }
    for c in chains {
        clip(&mut work, c, pool)?;
    }
    Ok(work)
}

/// Whether stretch `k` of loop `l` is reached differently from the one after it.
fn held_differs(l: &[(Trim, bool)], k: usize) -> bool {
    match (l.get(k), l.get((k + 1) % l.len())) {
        (Some((_, a)), Some((_, b))) => a != b,
        _ => false,
    }
}

/// The parts of `chain` inside the face, each between the vertices where it crosses the face's
/// boundary; a part that closes inside it gets two vertices of its own.
fn clip(work: &mut Work, mut chain: Chain, pool: &mut Vec<Point3>) -> Result<()> {
    // Two cuts a sliver of a cell apart, either side of a grid node, make a chord too short to
    // say which way the curve runs: the second is left out.
    let unit = |q: Vec2| Vec2::new(q.x / work.cell.x, q.y / work.cell.y);
    let Some(&last) = chain.uvs.last() else { return Ok(()) };
    let mut thin: Vec<Vec2> = Vec::with_capacity(chain.uvs.len());
    for &q in chain.uvs.iter().take(chain.uvs.len() - 1) {
        if thin.last().is_none_or(|&p| unit(q - p).norm() >= 0.25) {
            thin.push(q);
        }
    }
    if thin.len() > 1 && thin.last().is_some_and(|&p| unit(last - p).norm() < 0.25) {
        thin.pop();
    }
    thin.push(last);
    chain.uvs = thin;
    // A point on the face's boundary is outside: the reached part of the surface beyond the face
    // often begins right at its boundary, and a chain can run along it there.
    let edge: Vec<(Vec2, Vec2)> = work
        .dom
        .samples()
        .iter()
        .flatten()
        .flat_map(|pl| {
            pl.windows(2).filter_map(|w| match w {
                [a, b] => Some((unit(*a), unit(*b))),
                _ => None,
            })
        })
        .collect();
    let off_edge = |q: Vec2| {
        let q = unit(q);
        edge.iter().all(|&(a, b)| {
            let d = b - a;
            let t = ((q - a).dot(d) / d.dot(d).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
            q.dist(a + d * t) > 0.05 // tol: a share of a cell, off the boundary
        })
    };
    let inside: Vec<bool> = chain.uvs.iter().map(|&q| work.dom.winding(q) != 0 && off_edge(q)).collect();
    let s = work.face.surface.clone();
    if chain.closed && inside.iter().all(|&i| i) {
        let mut uvs = chain.uvs;
        uvs.pop();
        let half = uvs.len() / 2;
        let a = pool.len();
        let (Some(&u0), Some(&uh)) = (uvs.first(), uvs.get(half)) else { return Ok(()) };
        pool.push(s.eval(u0.x, u0.y));
        pool.push(s.eval(uh.x, uh.y));
        let first: Vec<Vec2> = uvs.iter().take(half + 1).copied().collect();
        let mut second: Vec<Vec2> = uvs.iter().skip(half).copied().collect();
        second.push(u0);
        work.runs.push(Run { uvs: first, ends: (a, a + 1) });
        work.runs.push(Run { uvs: second, ends: (a + 1, a) });
        return Ok(());
    }
    let n = chain.uvs.len();
    // A closed chain that leaves the face is read from a point outside it.
    let start = if chain.closed { inside.iter().position(|&i| !i).unwrap_or(0) } else { 0 };
    let order: Vec<usize> = if chain.closed {
        (0..n.saturating_sub(1)).map(|k| (start + k) % (n - 1)).chain([start]).collect()
    } else {
        (0..n).collect()
    };
    let mut current: Option<(usize, Vec<Vec2>)> = None;
    for w in order.windows(2) {
        let &[i, j] = w else { continue };
        let (Some(&a), Some(&b)) = (chain.uvs.get(i), chain.uvs.get(j)) else { continue };
        match (inside.get(i).copied().unwrap_or(false), inside.get(j).copied().unwrap_or(false)) {
            (false, true) => {
                let (v, uv) = crossing(work, a, b)?;
                current = Some((v, vec![uv, b]));
            }
            (true, true) => {
                if let Some((_, pts)) = current.as_mut() {
                    pts.push(b);
                }
            }
            (true, false) => {
                let (v, uv) = crossing(work, a, b)?;
                if let Some((from, mut pts)) = current.take() {
                    pts.push(uv);
                    work.runs.push(Run { uvs: pts, ends: (from, v) });
                }
            }
            (false, false) => {}
        }
    }
    if current.is_some() {
        return Err(Error::Numerical("a curve where a swept face meets the swept solid's inside ends inside the face".into()));
    }
    Ok(())
}

/// The vertex where the boundary of the face crosses the segment from `a` to `b`: the vertex on
/// its boundary where the reached part begins nearest the segment.
fn crossing(work: &Work, a: Vec2, b: Vec2) -> Result<(usize, Vec2)> {
    let unit = |q: Vec2| Vec2::new(q.x / work.cell.x, q.y / work.cell.y);
    let to_segment = |p: Vec2| {
        let (p, a, b) = (unit(p), unit(a), unit(b));
        let d = b - a;
        let t = ((p - a).dot(d) / d.dot(d).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        p.dist(a + d * t)
    };
    let best = work.marks.iter().map(|&(v, uv)| (v, uv, to_segment(uv))).min_by(|x, y| x.2.total_cmp(&y.2));
    match best {
        Some((v, uv, d)) if d <= 4.0 => Ok((v, uv)),
        _ => Err(Error::Numerical(
            "a curve where a swept face meets the swept solid's inside crosses the face's boundary where nothing was found".into(),
        )),
    }
}
