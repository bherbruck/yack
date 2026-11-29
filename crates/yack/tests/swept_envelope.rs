// yack: the envelope strategy's first routed case: an ellipsoid slid aslant, against closed forms derived here.
#![allow(clippy::unwrap_used, clippy::disallowed_methods)] // test helpers; the facade rules are for src/
use std::f64::consts::PI;
use yack::prelude::*;

/// The semi-axes of the egg (a stretched unit ball) and the slide, as in brep-bench's ellipsoid-pushed-aslant-through-plate.
const AXES: [f64; 3] = [3.0, 2.0, 1.5];
const SLIDE: [f64; 3] = [4.0, 3.0, 12.0];

fn egg() -> Solid {
    let stretch = Affine::from_rows([[AXES[0], 0.0, 0.0, -2.0], [0.0, AXES[1], 0.0, -1.5], [0.0, 0.0, AXES[2], -4.0]]).unwrap();
    sphere(&Frame::WORLD, 1.0).unwrap().transform_affine(&stretch).unwrap()
}

/// The area of the ellipsoid's shadow on a plane square to the unit `u`: pi * sqrt(b^2 c^2 ux^2 + a^2 c^2 uy^2 + a^2 b^2 uz^2)
/// (the area of the ellipse an ellipsoid's silhouette is; the standard projection formula, derived from the quadric's
/// inverse matrix).
fn shadow(u: [f64; 3]) -> f64 {
    let [a, b, c] = AXES;
    PI * (b * b * c * c * u[0] * u[0] + a * a * c * c * u[1] * u[1] + a * a * b * b * u[2] * u[2]).sqrt()
}

fn unit() -> ([f64; 3], f64) {
    let len = SLIDE.iter().map(|x| x * x).sum::<f64>().sqrt();
    (SLIDE.map(|x| x / len), len)
}

#[test]
fn an_ellipsoid_slid_aslant_sweeps_its_volume_and_its_shadow_times_the_slide() {
    let (u, len) = unit();
    let want = 4.0 / 3.0 * PI * AXES[0] * AXES[1] * AXES[2] + len * shadow(u);
    let swept = egg().swept(&Motion::slide(SLIDE)).unwrap();
    assert!(swept.check().is_empty(), "{:?}", swept.check());
    assert!((swept.volume() - want).abs() < 1e-6 * want, "{} against {want}", swept.volume());
}

/// A plate z in 0..4 the egg passes wholly through (it starts below z = 0 and ends above 4, and the cylinder it sweeps
/// stays inside the plate sideways): the plate loses a slab of the swept cylinder, whose section by a horizontal plane
/// is the shadow's area over |uz|.
#[test]
fn a_plate_the_ellipsoid_is_pushed_wholly_through_loses_the_swept_cylinders_slab() {
    let (u, _) = unit();
    let plate = block(&Frame::at([-15.0, -15.0, 0.0]), [30.0, 30.0, 4.0]).unwrap();
    let want = 30.0 * 30.0 * 4.0 - 4.0 * shadow(u) / u[2];
    let cut = plate.cut_swept(&egg(), &Motion::slide(SLIDE)).unwrap();
    assert!(cut.check().is_empty(), "{:?}", cut.check());
    assert!((cut.volume() - want).abs() < 1e-6 * want, "{} against {want}", cut.volume());
}
