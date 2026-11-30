// yack: a checked builder of springrep `Brep`s for yack-bridge (moved from springrep's facade/bridge.rs, M3 W10).
//! What `yack-bridge` needs that springrep keeps crate-private: building a `Brep` entity by entity
//! (with local tolerances and face names), finished by springrep's own checker.

use yack_base::kernel::{Error, Result};
use yack_check as check;
use yack_geom::{Curve, Surface};
use yack_math::kernel::Point3;
use yack_topo::{Brep, CoedgeSpec, EdgeId, FaceId, FaceName, LoopId, ShellId, SolidId, VertexId};

/// A `Brep` under construction. Entities get ids in the order they are added.
#[derive(Debug, Default)]
pub struct Builder {
    b: Brep,
}

impl Builder {
    /// An empty builder.
    pub fn new() -> Builder {
        Builder::default()
    }

    /// A vertex at `p` standing for the ball of radius `tol` (at most `tol::LINEAR` means exact).
    pub fn vertex(&mut self, p: Point3, tol: f64) -> VertexId {
        let v = self.b.add_vertex(p);
        self.b.set_vertex_tolerance(v, tol);
        v
    }

    /// The edge of `curve` over `range` from `start` to `end`, with local tolerance `tol`.
    pub fn edge(&mut self, curve: Curve, range: (f64, f64), start: VertexId, end: VertexId, tol: f64) -> EdgeId {
        let e = self.b.add_edge(curve, range, start, end);
        self.b.set_edge_tolerance(e, tol);
        e
    }

    /// A degenerate edge (a pole or apex) at `vertex`, its pcurves over `range`.
    pub fn degenerate_edge(&mut self, vertex: VertexId, range: (f64, f64)) -> EdgeId {
        self.b.add_degenerate_edge(vertex, range)
    }

    /// A face on `surface`, its outward normal the natural one unless `reversed`.
    pub fn face(&mut self, surface: Surface, reversed: bool, names: Vec<FaceName>) -> FaceId {
        self.b.add_face(surface, reversed, names)
    }

    /// A loop of `face`, outer first.
    pub fn add_loop(&mut self, face: FaceId, coedges: Vec<CoedgeSpec>) -> LoopId {
        self.b.add_loop(face, coedges)
    }

    /// A shell of `faces`.
    pub fn shell(&mut self, faces: Vec<FaceId>) -> ShellId {
        self.b.add_shell(faces)
    }

    /// A solid whose first `outer` shells bound it from outside, the rest voids.
    pub fn solid(&mut self, shells: Vec<ShellId>, outer: usize) -> SolidId {
        self.b.add_solid_of(shells, outer)
    }

    /// The `Brep` so far, unchecked (to read back what springrep made of it, such as a projected
    /// pcurve's parameters, before building it again).
    pub fn peek(&self) -> &Brep {
        &self.b
    }

    /// The built `Brep`, or `InvalidResult` with springrep's checker's issues. Before the checker,
    /// the canonical forms springrep's kernel takes for granted and its checker does not test: every
    /// line's direction is unit (its parameter is arc length). A body that breaks one declines
    /// (`Unsupported`), so it never reaches a native rung that trusts it.
    pub fn finish(self) -> Result<Brep> {
        if let Some(e) = self.b.edge_ids().find(|&e| matches!(&self.b.edge(e).curve, Some(Curve::Line(l)) if (l.dir.norm() - 1.0).abs() > yack_tol::ANGULAR)) {
            return Err(Error::Unsupported(format!("bridge: the line of edge {e:?} has a direction that is not unit (its parameter is not arc length)")));
        }
        let issues = check::check(&self.b);
        if issues.is_empty() {
            Ok(self.b)
        } else {
            Err(Error::InvalidResult(issues.into_iter().map(|i| i.message).collect()))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use yack_geom::Line;
    use yack_math::kernel::Vec3;

    /// A builder with one edge on the line from the origin along `dir`, over `range`.
    fn one_line(dir: Vec3, range: (f64, f64)) -> Builder {
        let mut b = Builder::new();
        let start = b.vertex(Point3::new(0.0, 0.0, 0.0), 0.0);
        let end = b.vertex(Point3::new(10.0, 0.0, 0.0), 0.0);
        b.edge(Curve::Line(Line { origin: Point3::new(0.0, 0.0, 0.0), dir }), range, start, end, 0.0);
        b
    }

    #[test]
    fn a_line_whose_direction_is_not_unit_declines() {
        let r = one_line(Vec3::new(10.0, 0.0, 0.0), (0.0, 1.0)).finish();
        assert!(matches!(&r, Err(Error::Unsupported(why)) if why.contains("not unit")), "{r:?}");
    }

    #[test]
    fn a_unit_line_goes_on_to_the_checker() {
        // a lone edge is no solid, so the checker refuses it, but not as a non-unit line
        let r = one_line(Vec3::new(1.0, 0.0, 0.0), (0.0, 10.0)).finish();
        assert!(!matches!(&r, Err(Error::Unsupported(why)) if why.contains("not unit")), "{r:?}");
    }
}
