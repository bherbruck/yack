// yack: normals at the joints of a sliver face a hair wide: smooth where the surfaces are, a crease where they are not.
#![allow(clippy::unwrap_used, clippy::disallowed_methods)] // test helpers; the facade rules are for src/
use yack::prelude::*;

/// A rib 1 wide, 6 deep and 4 tall, both its top edges (along z) rounded at ½ less 4.5e-7: the two
/// rounds leave a sliver of top 9e-7 wide between them, at x = r and x = 1 − r. Narrower than the
/// pick distance, so each round holds the other's joint too, and its normal there is turned from
/// the top's by 9e-7 over the radius ½: 1.8e-6, over the tolerance on normals.
fn rounded_rib() -> (Solid, f64) {
    let rib = block(&Frame::WORLD, [1.0, 6.0, 4.0]).unwrap();
    let radius = 0.5 - 4.5e-7;
    let edges = [rib.edge_at([0.0, 6.0, 2.0]).unwrap(), rib.edge_at([1.0, 6.0, 2.0]).unwrap()];
    (rib.fillet(&edges, radius).unwrap(), radius)
}

fn is(n: Option<Vec3>, want: [f64; 3]) -> bool {
    n.is_some_and(|n| (n.x - want[0]).abs() < 1e-9 && (n.y - want[1]).abs() < 1e-9 && (n.z - want[2]).abs() < 1e-9)
}

#[test]
fn the_joints_of_a_sliver_between_two_rounds_are_smooth() {
    let (rib, r) = rounded_rib();
    assert!(rib.check().is_empty());
    // Closed form: each round is tangent to the top plane y = 6 at x = r and x = 1 − r, and to its
    // side plane (x = 0 or x = 1) at y = 6 − r; the normal at every one of them is the plane's.
    let joints = [
        ([r, 6.0, 2.0], [0.0, 1.0, 0.0]),
        ([1.0 - r, 6.0, 2.0], [0.0, 1.0, 0.0]),
        ([0.0, 6.0 - r, 2.0], [-1.0, 0.0, 0.0]),
        ([1.0, 6.0 - r, 2.0], [1.0, 0.0, 0.0]),
    ];
    for (p, want) in joints {
        let got = rib.normal_at(&[p]).unwrap().remove(0);
        assert!(is(got, want), "{p:?}: {got:?} against {want:?}");
    }
}

#[test]
fn a_box_edge_is_still_a_crease() {
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0]).unwrap();
    assert_eq!(b.normal_at(&[[5.0, 0.0, 10.0]]).unwrap(), vec![None]);
}

#[test]
fn a_real_angle_at_the_same_sliver_width_is_still_a_crease() {
    // A roof 2 wide whose two slopes (1e-3 rise per unit) meet a flat sliver 1e-6 wide at its
    // ridge, at x = 1 ∓ 5e-7: each joint turns the normal by 1e-3 radian, a thousand times the
    // tolerance and over what the sliver's width allows at any radius.
    let (l, rr) = (1.0 - 5e-7, 1.0 + 5e-7);
    // The slopes start at the eaves (y = 6) and climb 1e-3 per unit across to the sliver's ends.
    let top = 6.0 + 1e-3 * (1.0 - 5e-7);
    let roof = Profile::polygon(&[[0.0, 0.0], [2.0, 0.0], [2.0, 6.0], [rr, top], [l, top], [0.0, 6.0]]).unwrap();
    let solid = extrude(&Frame::WORLD, &roof, 4.0).unwrap();
    assert!(solid.check().is_empty());
    for x in [l, rr] {
        assert_eq!(solid.normal_at(&[[x, top, 2.0]]).unwrap(), vec![None], "x = {x}");
    }
}
