// yack: fillet/bezier-dome-one-edge at yack-blend's level: the rolling-ball round of the dome block's edge y = 0, radius 1 (w-h5, measurement: what the native rolling ball does).
#![allow(clippy::unwrap_used, clippy::expect_used)]

use yack_build::primitive;
use yack_math::kernel::{Frame, Vec3};

/// The bench's block under a bicubic Bezier dome; prints the verdict of the native rolling-ball fillet of the edge near (10, 0, 5):
/// run with `cargo test -p yack-blend --test dome_fillet -- --ignored --nocapture`.
#[test]
#[ignore = "measurement: prints the rolling ball's verdict on the dome's edge (cargo test -p yack-blend --test dome_fillet -- --ignored --nocapture)"]
fn the_domes_edge_rounded_by_the_rolling_ball() {
    let k = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let z: Vec<Vec<f64>> = [[4.0, 6.0, 7.0, 5.0], [6.0, 14.0, 12.0, 7.0], [5.0, 13.0, 16.0, 8.0], [3.0, 6.0, 8.0, 6.0]].iter().map(|r| r.to_vec()).collect();
    let dome = primitive::slab(&Frame::WORLD, [20.0, 20.0], (&k, &k), &z, "s").unwrap();
    let target = Vec3::new(10.0, 0.0, 5.0);
    let edge = dome
        .edge_ids()
        .min_by(|&a, &b| {
            let d = |e| {
                let x = dome.edge(e);
                x.curve.as_ref().map_or(f64::INFINITY, |c| (0..=20).map(|i| c.eval(x.range.0 + (x.range.1 - x.range.0) * i as f64 / 20.0).dist(target)).fold(f64::INFINITY, f64::min))
            };
            d(a).total_cmp(&d(b))
        })
        .unwrap();
    match yack_blend::fillet_edges(&dome, &[edge], 1.0, "r") {
        Ok(r) => eprintln!("DOME native rolling ball answered: volume {} area {}", yack_measure::volume(&r), yack_measure::area(&r)),
        Err(e) => eprintln!("DOME native rolling ball: {e}"),
    }
}
