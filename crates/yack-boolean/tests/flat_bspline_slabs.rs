// yack: two slabs united along a plane where each has a Bézier face lying flat in it (bench nurbs/flat-bspline-slabs-united).
//! The box [0, 10]² × [0, 4] whose top is the bicubic Bézier net (xᵢ, yⱼ, 4), x = 0, 2, 7, 10 and
//! y = 0, 4, 5, 10, united with the box [5, 15] × [3, 13] × [4, 7] whose bottom is the biquadratic
//! net (xᵢ, yⱼ, 4), x = 5, 12, 15 and y = 3, 4, 13. Every control point lies in z = 4 and each
//! net's x and y rise with its parameters, so each patch is exactly its square of that plane: the
//! union is the two boxes, V = 10·10·4 + 10·10·3 = 700, and its area theirs less the 5 × 7 of the
//! plane they share, twice: A = 360 + 320 − 2·35 = 610.
#![allow(clippy::unwrap_used)] // a test file: a failed setup is a failed test

use yack_build::sewn::{Patch, sewn};
use yack_geom::BSpline;
use yack_math::kernel::Point3;

/// The box [x0, x1] × [y0, y1] × [z0, z1] whose face at `z = flat` is the Bézier net on the grid
/// `xs` × `ys` in that plane (its first and last values the box's), sewn from that patch and five
/// flat fills, the fills' edges along the net's sides being the net's own side curves.
fn slab(xs: &[f64], ys: &[f64], (z0, z1): (f64, f64), flat: f64) -> yack_topo::Brep {
    let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
    let net: Vec<Vec<Point3>> = xs.iter().map(|&x| ys.iter().map(|&y| p(x, y, flat)).collect()).collect();
    let (x0, x1) = (*xs.first().unwrap(), *xs.last().unwrap());
    let (y0, y1) = (*ys.first().unwrap(), *ys.last().unwrap());
    let other = if flat == z1 { z0 } else { z1 };
    let bezier = |c: Vec<Point3>| {
        let n = c.len();
        BSpline::new(n - 1, std::iter::repeat_n(0.0, n).chain(std::iter::repeat_n(1.0, n)).collect(), c).unwrap()
    };
    let line = |a: Point3, b: Point3| bezier(vec![a, b]);
    // The net's sides as the net runs them (v = 0 along u, u = 1 along v, then back), each taken
    // the other way by the wall below it, so every edge is used once each way.
    let along_x = |y: f64, rev: bool| {
        let mut c: Vec<Point3> = xs.iter().map(|&x| p(x, y, flat)).collect();
        if rev {
            c.reverse();
        }
        bezier(c)
    };
    let along_y = |x: f64, rev: bool| {
        let mut c: Vec<Point3> = ys.iter().map(|&y| p(x, y, flat)).collect();
        if rev {
            c.reverse();
        }
        bezier(c)
    };
    let (c00, c10, c11, c01) = (p(x0, y0, flat), p(x1, y0, flat), p(x1, y1, flat), p(x0, y1, flat));
    let down = |q: Point3| p(q.x, q.y, other);
    // A wall under the net's side from `a` to `b` (run b → a here): b → a along the side, down at a,
    // across, up at b.
    let wall = |side: BSpline, a: Point3, b: Point3| Patch::PlanarFill { boundary: vec![side, line(a, down(a)), line(down(a), down(b)), line(down(b), b)] };
    let patches = vec![
        Patch::Bezier { ctrl: net },
        wall(along_x(y0, true), c00, c10),
        wall(along_y(x1, true), c10, c11),
        wall(along_x(y1, false), c11, c01),
        wall(along_y(x0, false), c01, c00),
        Patch::PlanarFill {
            boundary: vec![
                line(down(c10), down(c00)),
                line(down(c00), down(c01)),
                line(down(c01), down(c11)),
                line(down(c11), down(c10)),
            ],
        },
    ];
    sewn(&patches, "s").unwrap()
}

#[test]
fn two_slabs_with_flat_bezier_faces_in_one_plane_unite_to_the_two_boxes() {
    let low = slab(&[0.0, 2.0, 7.0, 10.0], &[0.0, 4.0, 5.0, 10.0], (0.0, 4.0), 4.0);
    let high = slab(&[5.0, 12.0, 15.0], &[3.0, 4.0, 13.0], (4.0, 7.0), 4.0);
    assert!((yack_measure::volume(&low) - 400.0).abs() <= 1e-9 * 400.0);
    assert!((yack_measure::volume(&high) - 300.0).abs() <= 1e-9 * 300.0);
    let both = yack_boolean::union(&low, &high).unwrap();
    let (v, a) = (yack_measure::volume(&both), yack_measure::area(&both));
    assert!((v - 700.0).abs() <= 1e-9 * 700.0, "volume {v} against 700");
    assert!((a - 610.0).abs() <= 1e-9 * 610.0, "area {a} against 610");
    assert!(yack_check::check(&both).is_empty(), "{:?}", yack_check::check(&both));
}
