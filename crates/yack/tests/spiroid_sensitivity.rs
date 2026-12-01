// yack: how the spiroid face gear's cut moves with its worm: the worm built by each engine, moved a hair, and split into more faces (w-h5, measurement only).
#![cfg(feature = "bakeoff")]
#![allow(clippy::unwrap_used, clippy::disallowed_methods)]
use yack::bakeoff::{self, Engine};
use yack::prelude::*;

/// The case swept/spiroid-face-gear-hobbed-by-its-worm up to its last step: the ring, and the worm whose screw_tapered thread `engine` built.
fn ring_and_worm(engine: Engine) -> (Solid, Solid) {
    let (tau, tan5, tan20) = (std::f64::consts::TAU, deg(5.0).tan(), deg(20.0).tan());
    let (r0, w) = (6.0 - tau * tan5, |u: f64| std::f64::consts::FRAC_PI_2 - u * tan20);
    let (a, b) = (r0 - 2.5, r0 + 2.5);
    let section = Profile::polygon(&[[a, -w(-2.5)], [b, -w(2.5)], [b, w(2.5)], [a, w(-2.5)]]).unwrap();
    let (y, z, x) = ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let start = Frame::new([-tau, 30.0, 6.0], y, z, x).unwrap();
    bakeoff::force_op("screw_tapered", engine);
    let thread = screw_tapered(&start, &section, Lead::per_radian(1.0), turns(10.0), tan5).unwrap();
    bakeoff::force(Engine::Both);
    let worm = thread.intersection(&cylinder(&Frame::new([0.0, 30.0, 6.0], y, z, x).unwrap(), 14.0, 52.0).unwrap()).unwrap();
    let quad = Profile::polygon(&[[40.0, -9.0], [52.0, -9.0], [52.0, -1.7], [40.0, -0.3]]).unwrap();
    let ring = revolve(&Frame::WORLD, &quad, deg(360.0)).unwrap();
    (ring, worm)
}

fn hob(ring: &Solid, worm: &Solid) -> Result<Solid> {
    let x = [1.0, 0.0, 0.0];
    let spin = Motion::turn([0.0, 30.0, 6.0], x, rad(0.0), turns(30.0));
    let mesh = Motion::turn(Point3::ORIGIN, Dir3::Z, deg(0.0), deg(-360.0));
    ring.cut_swept(worm, &Motion::together(vec![spin, mesh]))
}

/// One cut, the default ladder (cadrs first), the worm as given; prints which engine built what.
fn report(label: &str, ring: &Solid, worm: &Solid) {
    let w = format!("worm built_by {} faces {} V {:.9}", bakeoff::built_by(worm), worm.faces().len(), worm.volume());
    match hob(ring, worm) {
        Ok(c) => eprintln!("SPIROID {label}: {w} | cut built_by {} V {:.9} A {:.9} faces {}", bakeoff::built_by(&c), c.volume(), c.area(), c.faces().len()),
        Err(e) => eprintln!("SPIROID {label}: {w} | cut refused: {e}"),
    }
}

/// Measurement only; slow (about a minute a cut): run the built test binary with `--ignored --nocapture`.
#[test]
#[ignore = "slow measurement: build with `cargo test -p yack --features bakeoff --test spiroid_sensitivity --no-run`, run the binary with --ignored --nocapture"]
fn the_spiroid_cut_against_the_worm_each_engine_builds_and_small_changes_of_it() {
    for (name, engine) in [("native-built thread", Engine::Native), ("cadrs-built thread", Engine::Cadrs)] {
        let (ring, worm) = ring_and_worm(engine);
        report(&format!("{name}, as built"), &ring, &worm);
        let moved = worm.transform(Rigid::translation([0.0, 4e-8, 0.0])).unwrap();
        report(&format!("{name}, worm moved 4e-8 along y"), &ring, &moved);
        // The same worm cut across by a plane square to its axis and put back together: more faces, the same solid.
        let halves = worm.split(&Plane::new([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap()).unwrap();
        match Solid::union_all(&[halves.back.clone(), halves.front.clone()]) {
            Ok(joined) => report(&format!("{name}, worm split by the plane x = 0 and re-joined"), &ring, &joined),
            Err(e) => eprintln!("SPIROID {name}: split worm re-join refused: {e}"),
        }
    }
}
