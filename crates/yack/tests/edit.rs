// yack: T1 checks of edits and maps through the public API, against closed forms (M1.4).
#![allow(clippy::unwrap_used, clippy::disallowed_methods)] // test helpers; the facade rules are for src/
use std::f64::consts::PI;

use yack::prelude::*;

fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-7 * want.abs().max(1.0), "{got} vs {want}");
}

/// The box (0, 0, 0)–(10, 20, 30).
fn brick() -> Solid {
    block(&Frame::WORLD, [10.0, 20.0, 30.0]).unwrap()
}

fn top(s: &Solid) -> FaceId {
    s.face_at([5.0, 10.0, 30.0]).unwrap()
}

#[test]
fn offset_grows_a_box_by_rounds() {
    let (a, b, c, d) = (10.0, 20.0, 30.0, 1.0);
    let s = brick().offset(d).unwrap();
    assert!(s.check().is_empty());
    let want = a * b * c + 2.0 * (a * b + b * c + c * a) * d + PI * d * d * (a + b + c) + 4.0 / 3.0 * PI * d * d * d;
    close(s.volume(), want);
}

#[test]
fn offset_faces_and_move_faces_lift_the_top() {
    let s = brick();
    let up = s.offset_faces(&[top(&s)], 2.0).unwrap();
    assert!(up.check().is_empty());
    close(up.volume(), 10.0 * 20.0 * 32.0);
    let moved = s.move_faces(&[top(&s)], &Rigid::translation([0.0, 0.0, 5.0])).unwrap();
    assert!(moved.check().is_empty());
    close(moved.volume(), 10.0 * 20.0 * 35.0);
}

#[test]
fn shell_opens_the_top() {
    let s = brick();
    let h = s.shell(&[top(&s)], 1.0).unwrap();
    assert!(h.check().is_empty());
    close(h.volume(), 10.0 * 20.0 * 30.0 - 8.0 * 18.0 * 29.0);
}

#[test]
fn shell_outward_grows_a_wall_outside() {
    let s = brick();
    let h = s.shell_outward(&[top(&s)], 1.0).unwrap();
    assert!(h.check().is_empty());
    let bb = h.bbox().unwrap();
    close(bb.min.x, -1.0);
    close(bb.max.x, 11.0);
    close(bb.min.z, -1.0);
    // The wall alone: less than the grown box, more than its floor.
    assert!(h.volume() > 12.0 * 22.0 && h.volume() < 12.0 * 22.0 * 31.0 - 6000.0, "{}", h.volume());
}

#[test]
fn thicken_makes_a_slab_of_a_face() {
    let s = brick();
    let t = s.thicken(&[top(&s)], 2.0, Join::Round).unwrap();
    assert!(t.check().is_empty());
    close(t.volume(), 10.0 * 20.0 * 2.0);
}

#[test]
fn delete_faces_fills_a_blind_hole() {
    let s = brick();
    let rod = cylinder(&Frame::at([5.0, 10.0, 20.0]), 2.0, 20.0).unwrap();
    let drilled = s.difference(&rod).unwrap();
    close(drilled.volume(), 6000.0 - PI * 4.0 * 10.0);
    let wall = drilled.face_at([7.0, 10.0, 25.0]).unwrap();
    let floor = drilled.face_at([5.0, 10.0, 20.0]).unwrap();
    let filled = drilled.delete_faces(&[wall, floor]).unwrap();
    assert!(filled.check().is_empty());
    close(filled.volume(), 6000.0);
}

#[test]
fn draft_tilts_the_sides() {
    let s = brick();
    let sides: Vec<FaceId> = [[0.0, 10.0, 15.0], [10.0, 10.0, 15.0], [5.0, 0.0, 15.0], [5.0, 20.0, 15.0]]
        .iter()
        .map(|&p| s.face_at(p).unwrap())
        .collect();
    let d = s.draft(&sides, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], deg(5.0)).unwrap();
    assert!(d.check().is_empty());
    assert!(d.volume() < s.volume(), "{}", d.volume());
}

#[test]
fn maps_scale_volume_by_their_determinant() {
    let s = brick();
    let twice = Similarity::from_rows([[2.0, 0.0, 0.0, 1.0], [0.0, 2.0, 0.0, 0.0], [0.0, 0.0, 2.0, 0.0]]).unwrap();
    close(s.transform(twice).unwrap().volume(), 8.0 * 6000.0);
    let stretch = Affine::from_rows([[3.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]]).unwrap();
    let a = s.transform_affine(&stretch).unwrap();
    assert!(a.check().is_empty());
    close(a.volume(), 3.0 * 6000.0);
    assert!(empty().transform(twice).unwrap().is_empty());
}

#[test]
fn a_face_of_another_solid_is_foreign() {
    let (s, other) = (brick(), brick());
    let e = s.offset_faces(&[top(&other)], 1.0).unwrap_err();
    assert_eq!((e.kind, e.op, e.arg), (ErrorKind::ForeignId, "offset_faces", Some("faces")));
}

#[test]
fn swept_sequences_go_leg_by_leg() {
    let one = brick().swept(&Motion::slide([1.0, 0.0, 0.0])).unwrap();
    let two = brick()
        .swept(&Motion::then(vec![Motion::slide([1.0, 0.0, 0.0]), Motion::slide([1.0, 0.0, 0.0])]))
        .unwrap();
    assert!(two.volume() > one.volume());
    // a sequence of sequences is one sequence: an empty one inside leaves the solid as it is
    let b = brick();
    assert_eq!(b.swept(&Motion::then(vec![Motion::then(vec![])])).unwrap().digest(), b.digest());
}

#[test]
fn a_rounded_shell_holds_more_than_a_sharp_one_outward() {
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0]).unwrap();
    let top = b.face_at([5.0, 5.0, 10.0]).unwrap();
    match (b.shell_outward(&[top], 1.0), b.shell_outward_rounded(&[top], 1.0)) {
        (Ok(sharp), Ok(round)) => assert!(round.volume() < sharp.volume()),
        (_, Err(e)) => assert_eq!(e.kind, ErrorKind::Unsupported, "{e}"),
        (Err(e), _) => panic!("{e}"),
    }
}

#[test]
fn offset_and_shell_faces_take_the_name_given() {
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0]).unwrap();
    let grown = b.offset(1.0).unwrap().named("grown");
    assert!(!grown.faces_tagged("grown").is_empty());
    let top = b.face_at([5.0, 5.0, 10.0]).unwrap();
    let hollow = b.shell(&[top], 1.0).unwrap().named("hollow");
    assert!(!hollow.faces_by("hollow", Role::Inner).is_empty(), "strategy {}", hollow.strategy());
}


#[test]
fn turns_together_and_from_a_start_angle() {
    let b = brick();
    let quarter = b.swept(&Motion::turn([0.0; 3], [0.0, 0.0, 1.0], deg(0.0), deg(90.0)));
    let later = b.swept(&Motion::turn([0.0; 3], [0.0, 0.0, 1.0], deg(90.0), deg(180.0)));
    if let (Ok(q), Ok(l)) = (&quarter, &later) {
        assert!((q.volume() - l.volume()).abs() < 1e-6 * q.volume(), "a quarter turn from 90° holds as much as one from 0°");
    }
    match b.swept(&Motion::together(vec![Motion::slide([2.0, 0.0, 0.0]), Motion::slide([0.0, 2.0, 0.0])])) {
        Ok(s) => assert!(s.volume() > b.volume() && s.check().is_empty()),
        Err(e) => assert_eq!(e.kind, ErrorKind::Unsupported, "{e}"),
    }
    assert_eq!(sewn(&[]).unwrap_err().kind, ErrorKind::Invalid);
    // a unit cube from five bilinear patches and a filled floor
    let p = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| Patch::Bezier {
        ctrl: vec![vec![a.into(), b.into()], vec![d.into(), c.into()]],
    };
    let line = |a: [f64; 3], b: [f64; 3]| Spline3::bezier(&[a, b]).unwrap();
    let (o, x, xy, y) = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]);
    let up = |q: [f64; 3]| [q[0], q[1], 1.0];
    let cube = sewn(&[
        p(up(o), up(x), up(xy), up(y)),
        p(o, x, up(x), up(o)),
        p(x, xy, up(xy), up(x)),
        p(xy, y, up(y), up(xy)),
        p(y, o, up(o), up(y)),
        Patch::PlanarFill { boundary: vec![line(o, x), line(x, xy), line(xy, y), line(y, o)] },
    ]);
    let c = cube.unwrap();
    assert!((c.volume() - 1.0).abs() < 1e-6, "{}", c.volume());
}

/// swept/tumbling-cube: cadrs sweeps a cube under two turns at once exactly (its polyhedron
/// path), so the answer is kept: exact-only refuses only where cadrs would mesh.
#[test]
fn a_tumbling_cube_is_swept_exactly() {
    let cube = block(&Frame::at([2.4, -0.6, 1.4]), [1.2, 1.2, 1.2]).unwrap();
    let roll = Motion::turn(Point3::new(2.0, 0.0, 0.0), Dir3::Z, deg(-18.75), deg(18.75));
    let tumble = Motion::turn(Point3::new(0.0, 0.5, 0.5), Dir3::X, deg(75.0), deg(-75.0));
    let s = cube.swept(&Motion::together(vec![roll, tumble])).unwrap();
    assert!(s.is_exact() && s.check().is_empty());
    assert!(s.volume() > cube.volume());
}

/// The meshed control: a cube climbing a screw whose lead grows is one cadrs sweeps only as a
/// mesh; it is refused, never answered faceted.
#[test]
fn a_climb_cadrs_only_meshes_is_refused() {
    let cube = block(&Frame::at([2.0, -0.5, 0.0]), [1.0, 1.0, 1.0]).unwrap();
    let climb = Motion::screw(Point3::ORIGIN, Dir3::Z, rad(0.0), rad(1.0), Lead::polynomial(vec![0.0, 0.5, 0.5]));
    match cube.swept(&climb) {
        Ok(s) => panic!("answered, strategy {}, volume {}", s.strategy(), s.volume()),
        Err(e) => assert_ne!(e.kind, ErrorKind::Internal, "{e}"),
    }
}

/// thicken/angle-bracket-{sharp,rounded}: the floor and one wall of a block, thickened outward
/// together; the crease between them mitred (168) or rounded by a quarter cylinder (166.28…).
#[test]
fn a_bracket_thickens_sharp_or_round() {
    let b = block(&Frame::WORLD, [10.0, 8.0, 10.0]).unwrap();
    let sheet = b.faces_at(&[[5.0, 4.0, 0.0], [0.0, 4.0, 5.0]]).unwrap();
    close(b.thicken(&sheet, 1.0, Join::Sharp).unwrap().volume(), 168.0);
    close(b.thicken(&sheet, 1.0, Join::Round).unwrap().volume(), 160.0 + 2.0 * PI);
}

/// nurbs/bspline-dome (case header: volume 3081.0055555555555): a 20 × 20 block's top replaced by
/// a clamped bicubic B-spline with a double knot, its sides re-trimmed to it.
#[test]
fn a_block_top_replaced_by_a_bspline() {
    let xs = [0.0, 3.0, 7.0, 11.0, 16.0, 20.0];
    let ys = [0.0, 5.0, 10.0, 15.0, 20.0];
    let z = [[3.0, 5.0, 6.0, 5.0, 4.0], [5.0, 9.0, 11.0, 8.0, 5.0], [6.0, 12.0, 15.0, 10.0, 6.0], [4.0, 10.0, 18.0, 9.0, 5.0], [5.0, 8.0, 9.0, 7.0, 4.0], [2.0, 4.0, 5.0, 4.0, 3.0]];
    let ctrl = xs.iter().zip(&z).map(|(&x, row)| ys.iter().zip(row).map(|(&y, &h)| Point3::new(x, y, h)).collect()).collect();
    let knots = [vec![0.0, 0.0, 0.0, 0.0, 0.4, 0.4, 1.0, 1.0, 1.0, 1.0], vec![0.0, 0.0, 0.0, 0.0, 1.0 / 3.0, 1.0, 1.0, 1.0, 1.0]];
    let top = Patch::Bspline { degree: [3, 3], knots, ctrl, weights: None };
    let b = block(&Frame::WORLD, [20.0, 20.0, 10.0]).unwrap();
    let s = b.replace_face(b.face_at([10.0, 10.0, 10.0]).unwrap(), &top).unwrap();
    assert!(s.check().is_empty());
    assert!((s.volume() - 3081.0055555555555).abs() < 1e-6 * 3081.0, "{}", s.volume());
    let fill = Patch::PlanarFill { boundary: Vec::new() };
    assert_eq!(b.replace_face(b.faces()[0], &fill).unwrap_err().kind, ErrorKind::Invalid);
}

/// fill/coons-patch-of-four-parabolas (case header: volume 1000): four parabolic arcs over the
/// square [0, 10]² filled, upright walls and a floor, sewn.
#[test]
fn a_block_capped_by_a_fill_of_four_parabolas() {
    let c = |p: &[[f64; 3]]| Spline3::bezier(p).unwrap();
    let arcs = [
        c(&[[0.0, 0.0, 10.0], [5.0, 0.0, 14.0], [10.0, 0.0, 10.0]]),
        c(&[[10.0, 0.0, 10.0], [10.0, 5.0, 6.0], [10.0, 10.0, 10.0]]),
        c(&[[10.0, 10.0, 10.0], [5.0, 10.0, 6.0], [0.0, 10.0, 10.0]]),
        c(&[[0.0, 10.0, 10.0], [0.0, 5.0, 14.0], [0.0, 0.0, 10.0]]),
    ];
    let corner = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
    let mut patches = vec![Patch::Fill { boundary: arcs.to_vec() }];
    for (i, arc) in arcs.iter().enumerate() {
        let ([ax, ay], [bx, by]) = (corner[i], corner[(i + 1) % 4]);
        let down = c(&[[bx, by, 10.0], [bx, by, 0.0]]);
        let floor = c(&[[bx, by, 0.0], [ax, ay, 0.0]]);
        let up = c(&[[ax, ay, 0.0], [ax, ay, 10.0]]);
        patches.push(Patch::PlanarFill { boundary: vec![arc.clone(), down, floor, up] });
    }
    let back = [corner[0], corner[3], corner[2], corner[1], corner[0]];
    let floor = back.windows(2).map(|w| c(&[[w[0][0], w[0][1], 0.0], [w[1][0], w[1][1], 0.0]])).collect();
    patches.push(Patch::PlanarFill { boundary: floor });
    let s = sewn(&patches).unwrap();
    assert!(s.check().is_empty());
    assert!((s.volume() - 1000.0).abs() < 1e-6 * 1000.0, "{}", s.volume());
}

/// fill/coons-patch-of-four-parabolas the short way: a 10³ block's top replaced by the fill of
/// the four arcs (case header: volume 1000).
#[test]
fn a_block_top_replaced_by_a_fill() {
    let c = |p: &[[f64; 3]]| Spline3::bezier(p).unwrap();
    let arcs = vec![
        c(&[[0.0, 0.0, 10.0], [5.0, 0.0, 14.0], [10.0, 0.0, 10.0]]),
        c(&[[10.0, 0.0, 10.0], [10.0, 5.0, 6.0], [10.0, 10.0, 10.0]]),
        c(&[[10.0, 10.0, 10.0], [5.0, 10.0, 6.0], [0.0, 10.0, 10.0]]),
        c(&[[0.0, 10.0, 10.0], [0.0, 5.0, 14.0], [0.0, 0.0, 10.0]]),
    ];
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0]).unwrap();
    let s = b.replace_face(b.face_at([5.0, 5.0, 10.0]).unwrap(), &Patch::Fill { boundary: arcs }).unwrap();
    assert!(s.check().is_empty());
    assert!((s.volume() - 1000.0).abs() < 1e-6 * 1000.0, "{}", s.volume());
}

/// Motion::through is exactly the then of the slides between its points (same solid, bit for bit).
#[test]
fn a_toolpath_through_points_is_its_slides() {
    let pts = [[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [5.0, 3.0, 1.0]].map(Point3::from);
    // each from its own ball: a cadrs sweep can depend on its lineage's session
    let ball = || sphere(&Frame::WORLD, 1.0).unwrap();
    let by_points = ball().swept(&Motion::through(&pts).unwrap()).unwrap();
    let by_slides = ball().swept(&Motion::then(vec![Motion::slide([5.0, 0.0, 0.0]), Motion::slide([0.0, 3.0, 1.0])])).unwrap();
    assert_eq!(by_points.digest(), by_slides.digest());
    assert_eq!(Motion::through(&pts[..1]).unwrap_err().kind, ErrorKind::Invalid);
}

/// Loop::tangent_chain bounds exactly the profile Profile::tangent_chain makes.
#[test]
fn a_tangent_chain_loop_bounds_its_profile() {
    let c = [
        ([30.0, 0.0].into(), 4.0),
        ([10.0, 10.0].into(), -3.0),
        ([0.0, 30.0].into(), 4.0),
        ([-10.0, 10.0].into(), -3.0),
        ([-30.0, 0.0].into(), 4.0),
        ([-10.0, -10.0].into(), -3.0),
        ([0.0, -30.0].into(), 4.0),
        ([10.0, -10.0].into(), -3.0),
    ];
    let l = Loop::tangent_chain(&c).unwrap();
    assert_eq!(l.segments().len(), 16);
    let a = extrude(&Frame::WORLD, &Profile::new(l, vec![]).unwrap(), 1.0).unwrap();
    let b = extrude(&Frame::WORLD, &Profile::tangent_chain(&c).unwrap(), 1.0).unwrap();
    assert_eq!(a.digest(), b.digest());
}

/// Motion::along_loop is the then of a slide per line and a turn per arc, from the loop's start.
#[test]
fn a_tool_carried_round_a_loop_is_its_slides_and_turns() {
    let l = Loop::starting_at([0.0, 0.0]).line_to([10.0, 0.0]).arc_ccw_to([10.0, 4.0], [10.0, 2.0]).line_to([0.0, 4.0]).arc_ccw_to([0.0, 0.0], [0.0, 2.0]).close().unwrap();
    let ball = sphere(&Frame::WORLD, 0.5).unwrap();
    let by_loop = ball.swept(&Motion::along_loop(&Frame::WORLD, &l).unwrap()).unwrap();
    let z = Vec3::new(0.0, 0.0, 1.0);
    let by_hand = ball.swept(&Motion::then(vec![
        Motion::slide([10.0, 0.0, 0.0]),
        Motion::turn([10.0, 2.0, 0.0], z, rad(0.0), deg(180.0)),
        Motion::slide([-10.0, 0.0, 0.0]),
        Motion::turn([0.0, 2.0, 0.0], z, rad(0.0), deg(180.0)),
    ]))
    .unwrap();
    assert!((by_loop.volume() - by_hand.volume()).abs() < 1e-9 * by_hand.volume(), "{} {}", by_loop.volume(), by_hand.volume());
}

/// A then of thens is one flat sequence: the same solid as the flat then.
#[test]
fn a_sequence_of_sequences_is_one_sequence() {
    let ball = || sphere(&Frame::WORLD, 1.0).unwrap();
    let flat = Motion::then(vec![Motion::slide([5.0, 0.0, 0.0]), Motion::slide([0.0, 3.0, 0.0]), Motion::slide([0.0, 0.0, 2.0])]);
    let nested = Motion::then(vec![Motion::then(vec![Motion::slide([5.0, 0.0, 0.0]), Motion::slide([0.0, 3.0, 0.0])]), Motion::slide([0.0, 0.0, 2.0])]);
    assert_eq!(flat, nested);
    assert_eq!(ball().swept(&flat).unwrap().digest(), ball().swept(&nested).unwrap().digest());
}

#[test]
fn an_outward_shell_keeps_the_blocks_face_names_on_the_inside() {
    let b = block(&Frame::at([-10.0, -10.0, 0.0]), [20.0, 20.0, 10.0]).unwrap().named("block");
    let s = b.shell_outward(&[b.face_by("block", Role::End).unwrap()], 2.0).unwrap();
    let roles: Vec<String> = s.faces().iter().map(|&f| format!("{:?}", s.face(f).unwrap().roles())).collect();
    // which rung built it (strategy() names the engine that answers, which a carried cadrs result
    // shares with springrep's own)
    #[cfg(feature = "bakeoff")]
    let by = yack::bakeoff::built_by(&s);
    #[cfg(not(feature = "bakeoff"))]
    let by = "(build with --features bakeoff)";
    assert_eq!(s.faces_by("block", Role::Side("x_min".into())).len(), 1, "built by {by}, faces {roles:?}");
    assert_eq!(s.faces_by("block", Role::Start).len(), 1, "built by {by}, faces {roles:?}");
    // the rim, where the open top was, keeps the top's name
    assert_eq!(s.faces_by("block", Role::End).len(), 1, "built by {by}, faces {roles:?}");
}

/// The four deleted inside and root rounds of brep-bench (edit/*-deleted): each a concave round whose only neighbours in
/// front are tangent to it, cut back by springrep's delete_faces (the -172 guard's concave exception), to the case's exact
/// volume and area, every face with a History origin.
#[cfg(feature = "bakeoff")]
#[test]
fn deleted_concave_rounds_are_cut_back_by_springrep_to_the_exact_solid() {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let kind_is = |s: &Solid, torus: bool| {
        s.faces_where(|f| if torus { matches!(f.kind(), SurfaceKind::Torus) } else { matches!(f.kind(), SurfaceKind::Cylinder { .. }) }).unwrap()
    };
    let ball_on_plate = {
        let plate = cylinder(&Frame::at([0.0, 0.0, -2.0]), 8.0, 2.0).unwrap().union(&sphere(&Frame::at([0.0, 0.0, 1.0]), 3.0).unwrap()).unwrap();
        plate.fillet(&[plate.edge_at([0.0, 8f64.sqrt(), 0.0]).unwrap()], 1.0).unwrap()
    };
    let blind_bore = {
        let bored = block(&Frame::at([-10.0, -10.0, 0.0]), [20.0, 20.0, 10.0]).unwrap();
        let bored = bored.difference(&cylinder(&Frame::at([0.0, 0.0, 4.0]), 4.0, 7.0).unwrap()).unwrap();
        bored.fillet(&[bored.edge_at([0.0, 4.0, 4.0]).unwrap()], 1.0).unwrap()
    };
    let boss = {
        let part = cylinder(&Frame::at([0.0, 0.0, -4.0]), 8.0, 4.0).unwrap().union(&cylinder(&Frame::WORLD, 3.0, 8.0).unwrap()).unwrap();
        part.fillet(&[part.edge_at([0.0, 3.0, 0.0]).unwrap()], 1.0).unwrap()
    };
    let l_block = {
        let l = Profile::polygon(&[[0.0, 0.0], [20.0, 0.0], [20.0, 5.0], [5.0, 5.0], [5.0, 15.0], [0.0, 15.0]]).unwrap();
        let b = extrude(&Frame::WORLD, &l, 8.0).unwrap();
        b.fillet(&[b.edge_at([5.0, 5.0, 4.0]).unwrap()], 2.0).unwrap()
    };
    // (name, rounded solid, its rounds, exact V, exact A), the case files' closed forms
    let cases = [
        ("ball-on-plate-root-round", kind_is(&ball_on_plate, true), ball_on_plate, 464.0 * PI / 3.0, 176.0 * PI),
        ("blind-bore-floor-round", kind_is(&blind_bore, true), blind_bore, 4000.0 - 96.0 * PI, 1600.0 + 48.0 * PI),
        ("boss-root-round", kind_is(&boss, true), boss, 328.0 * PI, 240.0 * PI),
        ("l-block-inside-round", kind_is(&l_block, false), l_block, 1200.0, 860.0),
    ];
    for (name, rounds, rounded, v, a) in cases {
        force_op("delete_faces", Engine::Springrep);
        let made = rounded.delete_faces(&rounds);
        force(Engine::Both);
        let s = made.unwrap_or_else(|e| panic!("{name}: {e:?}"));
        assert_eq!(built_by(&s), "springrep", "{name}");
        assert!(s.check().is_empty(), "{name}: {:?}", s.check());
        close(s.volume(), v);
        close(s.area(), a);
        assert!((s.volume() - v).abs() <= 1e-9 * v, "{name}: V {} against {v}", s.volume());
        assert!((s.area() - a).abs() <= 1e-9 * a, "{name}: A {} against {a}", s.area());
        let h = s.history();
        let unnamed: Vec<_> = s.faces().into_iter().filter(|&f| h.origins(f).is_empty()).collect();
        assert!(unnamed.is_empty(), "{name}: faces without an origin {unnamed:?}");
    }
}

/// A convex round with only tangent rounds in front still refuses on springrep's delete_faces: one corner torus of a block
/// whose vertical edges are rounded 3 and whose top outline is rounded 1 (the guard's own case: answering it lost 3.2 of
/// volume where the delete must add material).
#[cfg(feature = "bakeoff")]
#[test]
fn a_convex_corner_round_with_tangent_neighbours_still_refuses_on_springrep() {
    use yack::bakeoff::{Engine, force, force_op};
    let b = block(&Frame::WORLD, [20.0, 12.0, 8.0]).unwrap();
    let sides: Vec<EdgeId> = [[0.0, 0.0], [20.0, 0.0], [20.0, 12.0], [0.0, 12.0]].iter().map(|&[x, y]| b.edge_at([x, y, 4.0]).unwrap()).collect();
    let b = b.fillet(&sides, 3.0).unwrap();
    let top = b.face_at([10.0, 6.0, 8.0]).unwrap();
    let rim = b.edges_of(top).unwrap();
    let rimmed = b.fillet(&rim, 1.0).unwrap();
    let corner = *rimmed.faces_where(|f| matches!(f.kind(), SurfaceKind::Torus)).unwrap().first().unwrap();
    force_op("delete_faces", Engine::Springrep);
    let made = rimmed.delete_faces(&[corner]);
    force(Engine::Both);
    let e = made.map(|s| s.volume()).unwrap_err();
    assert_eq!(e.kind, ErrorKind::Unsupported, "{e:?}");
}
