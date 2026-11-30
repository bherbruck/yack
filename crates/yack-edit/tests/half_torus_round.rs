// yack: a half torus's outer rim rounded (brep-bench edit/half-torus-outer-rim-round-deleted's first step) against a closed form (w-h5).
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::f64::consts::PI;
use yack_build::primitive;
use yack_geom::Curve;
use yack_math::kernel::{Frame, Vec3};
use yack_measure as measure;

/// The half torus above z = 0 (major 6, minor 2), its outer rim at radius 8 rounded 0.5. The rolling circle's centre lies 0.5 above the
/// plane and 2 - 0.5 from the tube's centre (6, 0) in the half plane: at radius 6 + sqrt(1.5^2 - 0.5^2) = 6 + sqrt 2. What the round
/// takes off is the solid of revolution of the sliver between the corner, the plane, the tube's circle and the rolling circle; by
/// Green's theorem its volume is |pi * the loop integral of x^2 dy|, here integrated along the two arcs (the plane's side has dy = 0).
#[test]
fn a_half_torus_outer_rim_rounded_loses_a_ring_of_the_corner_sliver() {
    let (big, small, r) = (6.0, 2.0, 0.5);
    let torus = primitive::torus(&Frame::WORLD, big, small, "t").unwrap();
    let slab = primitive::block(&Frame::WORLD.translated(Vec3::new(-10.0, -10.0, 0.0)), Vec3::new(20.0, 20.0, 5.0), "s").unwrap();
    let half = yack_boolean::intersection(&torus, &slab).unwrap();
    let want_half = PI * PI * big * small * small;
    assert!((measure::volume(&half) - want_half).abs() < 1e-6 * want_half, "{}", measure::volume(&half));
    let rim = half
        .edge_ids()
        .find(|&e| matches!(&half.edge(e).curve, Some(Curve::Circle(c)) if (c.radius - (big + small)).abs() < 1e-6))
        .unwrap();
    let rounded = yack_edit::fillet_edges(&half, &[rim], r, "r").expect("the native round of a half torus's rim");
    assert!(yack_check::check(&rounded).is_empty(), "{:?}", yack_check::check(&rounded));
    // The closed form.
    let cx = big + ((small - r) * (small - r) - r * r).sqrt();
    let phi = (r / (cx - big)).atan(); // the angle of the rolling centre about the tube's centre
    let simpson = |f: &dyn Fn(f64) -> f64, a: f64, b: f64| {
        let n = 20000;
        let h = (b - a) / n as f64;
        (0..=n).map(|i| f(a + h * i as f64) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
    };
    // the tube's arc from the corner (angle 0) up to the contact (angle phi): x = 6 + 2 cos t, dy = 2 cos t dt
    let tube = simpson(&|t| (big + small * t.cos()).powi(2) * small * t.cos(), 0.0, phi);
    // the rolling circle from its contact with the tube, angle phi about its centre (the same direction), down to the plane at -pi/2:
    // x = cx + r cos t, dy = r cos t dt
    let roll = simpson(&|t| (cx + r * t.cos()).powi(2) * r * t.cos(), phi, -PI / 2.0);
    let removed = (PI * (tube + roll)).abs();
    let want = want_half - removed;
    assert!((measure::volume(&rounded) - want).abs() < 1e-6 * want, "{} against {want} (removed {removed})", measure::volume(&rounded));
}
