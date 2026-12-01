// yack: T1 checks of booleans and splits through the public API, against closed forms.
#![allow(clippy::unwrap_used, clippy::disallowed_methods)] // test helpers; the facade rules are for src/
use std::f64::consts::PI;

use yack::prelude::*;

fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-7 * want.abs().max(1.0), "{got} vs {want}");
}

fn cube(at: [f64; 3]) -> Solid {
    block(&Frame::at(at), [2.0, 2.0, 2.0]).unwrap()
}

#[test]
fn overlapping_cubes() {
    let (a, b) = (cube([0.0; 3]), cube([1.0, 1.0, 1.0]));
    close(a.union(&b).unwrap().volume(), 15.0);
    close(a.intersection(&b).unwrap().volume(), 1.0);
    let d = a.difference(&b).unwrap();
    close(d.volume(), 7.0);
    assert!(d.check().is_empty());
}

#[test]
fn a_drilled_block() {
    let b = block(&Frame::at([-5.0, -5.0, 0.0]), [10.0, 10.0, 4.0]).unwrap();
    let rod = cylinder(&Frame::at([0.0, 0.0, -1.0]), 2.0, 6.0).unwrap();
    let d = b.difference(&rod).unwrap();
    assert!(d.check().is_empty());
    close(d.volume(), 400.0 - PI * 4.0 * 4.0);
    assert_eq!(d.betti(), [1, 1, 0]);
}

#[test]
fn empties_are_identities() {
    let a = cube([0.0; 3]);
    close(a.union(&empty()).unwrap().volume(), 8.0);
    assert!(a.intersection(&empty()).unwrap().is_empty());
    close(a.difference(&empty()).unwrap().volume(), 8.0);
    assert!(empty().difference(&a).unwrap().is_empty());
    assert!(Solid::union_all(&[]).unwrap().is_empty());
}

#[test]
fn union_all_and_difference_all() {
    let row: Vec<Solid> = (0..3).map(|i| cube([f64::from(i) * 1.5, 0.0, 0.0])).collect();
    close(Solid::union_all(&row).unwrap().volume(), 8.0 * 3.0 - 2.0 * 2.0);
    let slab = block(&Frame::at([-1.0, 0.5, 0.5]), [8.0, 1.0, 1.0]).unwrap();
    close(slab.difference_all(&row).unwrap().volume(), 8.0 - 5.0);
}

#[test]
fn a_split_cube() {
    let a = cube([0.0; 3]);
    let s = a.split(&Plane::new([0.0, 0.0, 0.5], [0.0, 0.0, 1.0]).unwrap()).unwrap();
    close(s.front.volume(), 6.0);
    close(s.back.volume(), 2.0);
}

#[test]
fn queries_on_a_block() {
    let a = cube([1.0, 2.0, 3.0]);
    let bb = a.bbox().unwrap();
    assert!((bb.min.x - 1.0).abs() < 1e-9 && (bb.max.z - 5.0).abs() < 1e-9);
    assert_eq!(a.classify(&[[2.0, 3.0, 4.0], [9.0, 9.0, 9.0], [1.0, 3.0, 4.0]]).unwrap(), vec![Side::In, Side::Out, Side::On]);
    let hits = a.raycast(&[Ray::new([0.0, 3.0, 4.0], [1.0, 0.0, 0.0]).unwrap()]).unwrap();
    assert_eq!(hits[0].len(), 2);
    assert!(a.mesh(0.01).unwrap().triangles.len() >= 12);
    let tops = a.faces_where(|f| matches!(f.kind(), yack::SurfaceKind::Plane { normal } if normal.z > 0.5)).unwrap();
    assert_eq!(tops.len(), 1);
    assert_eq!(a.edges_of(tops[0]).unwrap().len(), 4);
}

#[test]
fn closest_pairs_meshes_and_vertices() {
    let (a, b) = (cube([0.0; 3]), cube([5.0, 0.0, 0.0]));
    let yack::Closest { distance: d, on_self: pa, on_other: pb } = a.closest_pair(&b).unwrap();
    close(d, 3.0);
    close(pa.x, 2.0);
    close(pb.x, 5.0);
    let m = a.mesh(0.01).unwrap();
    assert!(m.is_watertight());
    close(m.volume(), 8.0);
    let corners: Vec<_> = a.vertices().into_iter().map(|v| a.vertex(v).unwrap().point()).collect();
    assert!(corners.iter().any(|p| p.x == 2.0 && p.y == 2.0 && p.z == 2.0));
    assert!(a.edges_where(|e| e.uses() == 2).unwrap().len() == 12);
    let touching = a.union(&cube([2.0, 2.0, 0.0])).unwrap();
    assert_eq!(touching.edges_where(|e| e.uses() == 4).unwrap().len(), 1);
}

#[test]
fn a_spline_loop_through_points_extrudes() {
    let l = Loop::through(&[[0.0, 0.0], [4.0, -1.0], [6.0, 2.0], [3.0, 5.0], [-1.0, 3.0]]).unwrap();
    let s = extrude(&Frame::WORLD, &Profile::new(l, vec![]).unwrap(), 2.0).unwrap();
    assert!(s.check().is_empty());
    assert!(s.volume() > 0.0);
}

#[test]
fn nearest_faces_edge_parameters_and_closest_with_insides() {
    let a = cube([0.0; 3]);
    let yack::NearestFace { face: f, distance: d } = a.nearest_face([1.0, 1.0, 5.0]).unwrap();
    close(d, 3.0);
    assert!(a.face(f).unwrap().normal().unwrap().z > 0.99);
    // inside counts: a held point is its own nearest point
    let c = a.closest(&[[1.0, 1.0, 1.0], [1.0, 1.0, 5.0]]).unwrap();
    close(c[0].z, 1.0);
    close(c[1].z, 2.0);
    let top = a.face(f).unwrap();
    close(top.closest([1.0, 1.0, -7.0]).unwrap().z, 2.0);
    let e = a.edge(a.edge_at([1.0, 0.0, 2.0]).unwrap()).unwrap();
    let [t0, t1] = e.range();
    let p = e.point(t0);
    assert!((p.x - e.ends()[0].x).abs() < 1e-12 && t1 > t0);
}

/// brep-bench swept/ball-along-spline-groove's plate and path: the ball carried along the spline with its frame fixed
/// (yack-swept's rung first since -321), the plate less its sweep, against the exact groove: half a tube of radius 3
/// along the path plus two quarter balls, V = 42·32·8 − (9πL/2 + 18π), A by the same parts (w-h1's oracle, L by
/// Gauss-Legendre to 1e-15): V 10173.828705390908, A 4026.639233136285.
#[test]
fn a_ball_grooves_a_plate_along_a_spline_to_the_exact_groove() {
    let (v, a) = (10173.828705390908, 4026.639233136285);
    let plate = block(&Frame::at([-6.0, -6.0, -8.0]), [42.0, 32.0, 8.0]).unwrap();
    let path = || Spline3::bezier(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [20.0, 20.0, 0.0], [30.0, 20.0, 0.0]]).unwrap();
    let tool = sphere(&Frame::WORLD, 3.0).unwrap().swept(&Motion::along(path(), FrameLaw::Fixed)).unwrap();
    #[cfg(feature = "bakeoff")]
    assert_eq!(yack::bakeoff::built_by(&tool), "native");
    assert!(tool.check().is_empty());
    let cut = plate.difference(&tool).unwrap();
    assert!(cut.check().is_empty());
    assert!((cut.volume() - v).abs() <= 1e-9 * v, "V {} against {v}", cut.volume());
    assert!((cut.area() - a).abs() <= 1e-9 * a, "A {} against {a}", cut.area());
    let h = cut.history();
    let unnamed: Vec<_> = cut.faces().into_iter().filter(|&f| h.origins(f).is_empty()).collect();
    assert!(unnamed.is_empty(), "faces without an origin: {unnamed:?}");
    // cadrs's rung, forced, still builds the groove (within its own 1e-7 of the exact one)
    #[cfg(feature = "bakeoff")]
    {
        use yack::bakeoff::{Engine, built_by, force, force_op};
        force_op("swept", Engine::Cadrs);
        let made = sphere(&Frame::WORLD, 3.0).unwrap().swept(&Motion::along(path(), FrameLaw::Fixed));
        force(Engine::Both);
        let tool = made.unwrap();
        assert_eq!(built_by(&tool), "cadrs");
        let cut = plate.difference(&tool).unwrap();
        assert!(cut.check().is_empty());
        assert!((cut.volume() - v).abs() <= 1e-7 * v, "cadrs V {} against {v}", cut.volume());
    }
}

#[test]
fn a_slid_block_is_a_longer_block() {
    let s = cube([0.0; 3]).swept(&Motion::slide([3.0, 0.0, 0.0])).unwrap();
    close(s.volume(), 8.0 + 2.0 * 2.0 * 3.0);
    // a single slide is yack-swept's since the swept promotion (-267)
    #[cfg(feature = "bakeoff")]
    assert_eq!(yack::bakeoff::built_by(&s), "native");
}

#[test]
fn the_same_program_twice_gives_the_same_digest() {
    let run = || {
        let plate = block(&Frame::at([-6.0, -6.0, -8.0]), [42.0, 32.0, 8.0]).unwrap();
        let path = Spline3::bezier(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [20.0, 20.0, 0.0], [30.0, 20.0, 0.0]]).unwrap();
        let tool = sphere(&Frame::WORLD, 3.0).unwrap().swept(&Motion::along(path, FrameLaw::Fixed)).unwrap();
        let cut = plate.difference(&tool).unwrap();
        let e = cut.edge_at([36.0, 26.0, -4.0]).unwrap();
        cut.fillet(&[e], 1.0).unwrap().named("done").digest()
    };
    assert_eq!(run(), run());
}

#[test]
fn cut_swept_is_the_difference_with_the_swept_tool() {
    let plate = block(&Frame::at([-6.0, -6.0, -8.0]), [42.0, 32.0, 8.0]).unwrap();
    let path = Spline3::bezier(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [20.0, 20.0, 0.0], [30.0, 20.0, 0.0]]).unwrap();
    let motion = Motion::along(path, FrameLaw::Fixed);
    let ball = sphere(&Frame::WORLD, 3.0).unwrap();
    let direct = plate.cut_swept(&ball, &motion).unwrap();
    let two_step = plate.difference(&ball.swept(&motion).unwrap()).unwrap();
    assert!(direct.check().is_empty());
    assert!((direct.volume() - two_step.volume()).abs() < 1e-3 * two_step.volume());
}

/// A native-built swept tool cadrs cannot take bridged (a sphere screwed into a coil: its cut
/// leaves cadrs an open shell): cut_swept's cadrs rung cuts with the tool's twin, the same sweep
/// by cadrs (brep-bench swept/coil-spring-pushed-aslant-through-plate, refused once cut_swept went
/// native-first).
#[test]
fn a_native_spring_cadrs_cannot_take_bridged_is_cut_with_its_twin() {
    let (o, z) = (Point3::from([0.0; 3]), Vec3::from([0.0, 0.0, 1.0]));
    let coil = Motion::screw(o, z, rad(0.0), deg(1080.0), Lead::per_turn(1.5));
    let spring = sphere(&Frame::at([2.0, 0.0, -12.0]), 0.4).unwrap().swept(&coil).unwrap();
    let plate = block(&Frame::at([-15.0, -15.0, 0.0]), [30.0, 30.0, 4.0]).unwrap();
    let cut = plate.cut_swept(&spring, &Motion::slide([3.0, 1.0, 18.0])).unwrap();
    assert!(cut.check().is_empty());
    assert!(cut.volume() < plate.volume());
}
