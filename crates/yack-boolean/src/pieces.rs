// yack: building a solid from trimmed face pieces: the operation every boolean ends in, as a module.
//! A solid from trimmed face pieces: the operation a boolean ends in, for any construction that
//! cuts faces along curves and keeps some of the pieces (a swept solid's envelope is one).
//!
//! The pieces are described as the boolean describes them. A pool of points (`pool`, each with its
//! local tolerance in `vtol`) holds every vertex; an edge piece ([`PieceGeom`]) is a stretch of a
//! curve between two pool vertices; a face ([`OutFace`]) is a surface and its loops of
//! [`Trim`]s, each naming an edge piece by its place in the piece list and running along it or
//! against it. [`split_face`] cuts one face's loops along cut trims into the regions they bound,
//! [`split_poles`] first puts a node on a pole's image where a cut arrives at it, and [`assemble`]
//! sews the faces the caller keeps into a solid; [`assemble_as_cut`] does so without merging
//! neighbouring faces on one surface, for a face cut along a curve that another operation needs as
//! an edge.
//!
//! What a caller must supply: every edge piece used by the faces is used by two of them running
//! opposite ways (or by pairs, where pieces of the result touch along it), and a pole by one; each
//! loop closes in its face's parameters; the faces bound material on the side their `reversed`
//! flag says.
//!
//! What is checked: the uses are paired and counted (an `InvalidResult` error names the piece that
//! is not used twice), neighbouring faces on one surface that meet only along a seam of the
//! result are merged (not by [`assemble_as_cut`]), shells are separated into solids (a shell of
//! negative volume must lie in one), and the result must pass the validity checker (an
//! `InvalidResult` error with the checker's issues). A face, piece or vertex that is named but
//! absent is a `Numerical` error. Nothing is ever returned unchecked.

pub use crate::sew::{OutFace, PieceGeom, assemble, assemble_as_cut};
pub use crate::split::split_poles;

use yack_base::kernel::Result;
use yack_geom::Surface;
use yack_topo::domain::Trim;

/// The regions of a face cut along `cuts`: `boundary` is the face's loops (outer first) of trims,
/// `cuts` are the cutting trims, each given in one direction. Each region is returned as its
/// loops, outer first. `vertex_tol` gives each pool vertex's tolerance. A cut `slit` names (by its
/// piece) may end where nothing else does: a contact, where another solid touches the face along a
/// curve; the face's loop then runs along it and back, or it is a loop of its own inside the face,
/// both ways along it. Without cuts the face is its own single region. Fails with
/// a `Numerical` error where the cuts and boundary do not bound closed regions.
pub fn split_face(
    surface: &Surface,
    reversed: bool,
    boundary: Vec<Vec<Trim>>,
    cuts: Vec<Trim>,
    vertex_tol: &dyn Fn(usize) -> f64,
    slit: &dyn Fn(usize) -> bool,
) -> Result<Vec<Vec<Vec<Trim>>>> {
    crate::arrange::split(surface, reversed, boundary, cuts, vertex_tol, slit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    use std::rc::Rc;
    use yack_geom::{Curve, Line, Plane};
    use yack_math::kernel::{Frame, Vec2, Vec3};
    use yack_tol as tol;
    use yack_topo::domain::UvMap;

    /// The pieces of a solid with plane faces: `pool` its vertices, and each face its outward normal
    /// and corners in order (either way round); an edge between two corners is one piece, shared.
    fn planar(pool: &[Vec3], faces: &[(Vec3, Vec<usize>)]) -> (Vec<OutFace>, Vec<PieceGeom>) {
        let mut pieces: Vec<PieceGeom> = Vec::new();
        let mut by_pair: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut out = Vec::new();
        for (normal, corners) in faces {
            let n = normal.unit().unwrap();
            let x = if n.z.abs() > 0.9 { Vec3::X } else { Vec3::Z.cross(n).unit().unwrap() };
            let o = pool[corners[0]];
            let frame = Frame::new(o, n, x).unwrap();
            let uv = |p: Vec3| Vec2::new((p - o).dot(frame.x), (p - o).dot(frame.y));
            // Counter-clockwise in the parameters, as an outer loop of a face not turned over runs.
            let mut ring = corners.clone();
            let shoelace: f64 =
                (0..ring.len()).map(|i| uv(pool[ring[i]]).cross(uv(pool[ring[(i + 1) % ring.len()]]))).sum();
            if shoelace < 0.0 {
                ring.reverse();
            }
            let mut trims = Vec::new();
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                let (lo, hi) = (a.min(b), a.max(b));
                let len = pool[lo].dist(pool[hi]);
                let piece = *by_pair.entry((lo, hi)).or_insert_with(|| {
                    let line = Line { origin: pool[lo], dir: (pool[hi] - pool[lo]).unit().unwrap() };
                    pieces.push(PieceGeom {
                        curve: Some(Rc::new(Curve::Line(line))),
                        range: (0.0, len),
                        v0: lo,
                        v1: hi,
                        tol: tol::LINEAR,
                    });
                    pieces.len() - 1
                });
                let forward = a == lo;
                let (t0, t1) = if forward { (0.0, len) } else { (len, 0.0) };
                let (uv0, uv1) = (uv(pool[a]), uv(pool[b]));
                let dir = (uv1 - uv0) / (t1 - t0);
                trims.push(Trim {
                    piece,
                    forward,
                    curve: pieces[piece].curve.clone(),
                    pole: Vec3::ZERO,
                    t0,
                    t1,
                    map: UvMap::Affine { origin: uv0 - dir * t0, dir },
                    uv0,
                    uv1,
                    v0: a,
                    v1: b,
                });
            }
            out.push(OutFace {
                surface: Surface::Plane(Plane { frame }),
                reversed: false,
                names: Default::default(),
                loops: vec![trims],
                memo: None,
                side: None,
            });
        }
        (out, pieces)
    }

    /// The cube [0, 2]³ with its top face in two halves, cut along x = 1 (vertices 8 and 9), and the
    /// front and back faces carrying the cut's ends.
    fn cube_with_split_top() -> (Vec<Vec3>, Vec<(Vec3, Vec<usize>)>) {
        let mut pool: Vec<Vec3> = (0..8)
            .map(|i| Vec3::new(2.0 * (i & 1) as f64, 2.0 * (i >> 1 & 1) as f64, 2.0 * (i >> 2 & 1) as f64))
            .collect();
        pool.extend([Vec3::new(1.0, 0.0, 2.0), Vec3::new(1.0, 2.0, 2.0)]);
        let faces = vec![
            (-Vec3::Z, vec![0, 1, 3, 2]),
            (Vec3::Z, vec![4, 8, 9, 6]),
            (Vec3::Z, vec![8, 5, 7, 9]),
            (-Vec3::Y, vec![0, 1, 5, 8, 4]),
            (Vec3::Y, vec![2, 3, 7, 9, 6]),
            (-Vec3::X, vec![0, 2, 6, 4]),
            (Vec3::X, vec![1, 3, 7, 5]),
        ];
        (pool, faces)
    }

    #[test]
    fn a_cut_face_is_kept_as_two_by_assemble_as_cut_and_merged_by_assemble() {
        // Closed forms: the cube's volume is 8 and its skin 24 however its top is divided.
        let (pool, faces) = cube_with_split_top();
        let vtol = vec![tol::LINEAR; pool.len()];
        let (out, pieces) = planar(&pool, &faces);
        let cut = assemble_as_cut(out, &pool, &vtol, &pieces).unwrap();
        assert_eq!(cut.face_ids().count(), 7);
        assert!((crate::measure::volume(&cut) - 8.0).abs() < 1e-9);
        assert!((crate::measure::area(&cut) - 24.0).abs() < 1e-9);
        let (out, pieces) = planar(&pool, &faces);
        let merged = assemble(out, &pool, &vtol, &pieces).unwrap();
        assert_eq!(merged.face_ids().count(), 6);
        assert!((crate::measure::volume(&merged) - 8.0).abs() < 1e-9);
    }

    #[test]
    fn a_sheet_that_is_not_closed_is_refused_as_a_cut() {
        // The cube without its top: one edge of each side face used once.
        let (pool, faces) = cube_with_split_top();
        let vtol = vec![tol::LINEAR; pool.len()];
        let open: Vec<_> = faces.into_iter().filter(|(n, _)| *n != Vec3::Z).collect();
        let (out, pieces) = planar(&pool, &open);
        assert!(assemble_as_cut(out, &pool, &vtol, &pieces).is_err());
    }

    #[test]
    fn a_face_with_no_cuts_is_its_own_region() {
        let plane = Surface::Plane(Plane { frame: Frame::WORLD });
        let regions = split_face(&plane, false, Vec::new(), Vec::new(), &|_| 1e-7, &|_| false).unwrap();
        assert_eq!(regions.len(), 1);
        assert!(regions.iter().all(Vec::is_empty));
    }

    #[test]
    fn no_faces_sew_to_no_solid() {
        let solid = assemble(Vec::new(), &[], &[], &[]).unwrap();
        assert_eq!(solid.solid_ids().count(), 0);
    }
}
