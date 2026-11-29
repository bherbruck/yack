// yack: the bridge carries cadrs's non-unit edge lines (`o + t·(b − a)`, t over 0..1) as unit lines, the edge's t and its pcurves scaled (lead package, 2026-11-28).
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing)]
use yack_cadrs::native::P3;
use yack_cadrs::{ChamferSpec, DefaultKernel, Kernel, Primitive};
use yack_geom::Curve;
use yack_math::kernel::Vec3;
use yack_topo::{Brep, EdgeId, FaceId};

/// cadrs's 10 mm box with its edge along x at y = 0, z = 10 chamfered 1 mm (the bevel's edges are
/// cadrs lines with a direction of the chord's length), carried to springrep, and cadrs's volume.
fn bridged_bevel() -> (Brep, f64) {
    let mut k = DefaultKernel::new();
    let id = k.primitive(&Primitive::Box { min: P3::new(0.0, 0.0, 0.0), max: P3::new(10.0, 10.0, 10.0) }).unwrap().first().unwrap();
    let edge = k.edges(id).unwrap().into_iter().find(|e| (e.mid - P3::new(5.0, 0.0, 10.0)).norm() < 1e-9).unwrap().id;
    let r = k.chamfer(id, &[edge], ChamferSpec::EqualDistance(1.0)).unwrap().bodies[0];
    let v = k.mass_properties(r).unwrap().volume;
    (yack_bridge::to_springrep(&(**k.get(r).unwrap()).clone(), &[]).unwrap(), v)
}

/// The edge of `b` whose middle is at `p`.
fn edge_at(b: &Brep, p: Vec3) -> EdgeId {
    b.edge_ids()
        .find(|&e| {
            let edge = b.edge(e);
            edge.curve.as_ref().is_some_and(|c| (c.eval(0.5 * (edge.range.0 + edge.range.1)) - p).norm() < 1e-9)
        })
        .unwrap()
}

#[test]
fn every_bridged_line_is_a_unit_line_and_its_pcurves_follow_it() {
    let (b, cadrs_volume) = bridged_bevel();
    assert!(yack_check::check(&b).is_empty());
    // 1000 less the bevel's prism, legs 1 along the 10 mm edge
    assert!((yack_measure::volume(&b) - 995.0).abs() < 1e-9 * 995.0);
    assert!((cadrs_volume - 995.0).abs() < 1e-6);
    let mut lines = 0;
    for e in b.edge_ids() {
        let edge = b.edge(e);
        let Some(Curve::Line(l)) = &edge.curve else { continue };
        lines += 1;
        assert!((l.dir.norm() - 1.0).abs() <= 1e-12, "edge {} dir {:?}", e.index(), l.dir);
        // t is arc length: the range spans the edge's length, and a point projects back to its t
        let (t0, t1) = edge.range;
        let (a, z) = (b.vertex(edge.start).point, b.vertex(edge.end).point);
        assert!(((t1 - t0).abs() - (z - a).norm()).abs() <= 1e-9, "edge {} range {:?}", e.index(), edge.range);
        let mid = 0.5 * (t0 + t1);
        assert!((Curve::Line(l.clone()).project(l.origin + l.dir * mid, t0.min(t1), t0.max(t1)) - mid).abs() <= 1e-9);
    }
    assert!(lines >= 14, "{lines} lines");
    // every coedge's pcurve puts the edge's points on its face
    for c in b.coedge_ids() {
        let co = b.coedge(c);
        let edge = b.edge(co.edge);
        let Some(curve) = &edge.curve else { continue };
        let ts: Vec<f64> = (0..=4).map(|i| edge.range.0 + (edge.range.1 - edge.range.0) * f64::from(i) / 4.0).collect();
        let face: FaceId = b.coedge_face(c);
        for (t, uv) in ts.iter().zip(b.coedge_uvs(c, &ts)) {
            let on = b.face(face).surface.eval(uv.x, uv.y);
            assert!((on - curve.eval(*t)).norm() <= 1e-6, "coedge {} at t {t}: {:?} vs {:?}", c.index(), on, curve.eval(*t));
        }
    }
}

/// The bridged bevel's top face has a cadrs chord line for its front edge; yack-edit's straight
/// chamfer of the back top edge (which checks the face's other edges) gives the same solid as on a
/// unit-line body: 1000 − 5 − 5.
#[test]
fn a_chamfer_beside_a_bridged_chord_line_is_the_unit_case() {
    let (b, _) = bridged_bevel();
    let back = edge_at(&b, Vec3::new(5.0, 10.0, 10.0));
    let top = b.face_ids().find(|&f| matches!(&b.face(f).surface, yack_geom::Surface::Plane(p) if (p.frame.origin.z - 10.0).abs() < 1e-9 && p.frame.z.z.abs() > 0.9)).unwrap();
    let cut = yack_edit::chamfer_two_straight(&b, back, top, 1.0, 1.0, "c").unwrap();
    assert!(yack_check::check(&cut).is_empty());
    assert!((yack_measure::volume(&cut) - 990.0).abs() < 1e-9 * 990.0, "volume {}", yack_measure::volume(&cut));
}
