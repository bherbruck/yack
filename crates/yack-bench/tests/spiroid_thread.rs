// yack: brep-bench swept/spiroid-face-gear-hobbed-by-its-worm's tapered thread alone, built by each engine and measured against its exact volume (a diagnostic for the native/cadrs gap on the whole case).
#![cfg(feature = "bakeoff")]
use std::collections::BTreeMap;
use yack::bakeoff::{Engine, built_by, force, force_op};
use yack::prelude::*;

/// What `s` is made of, by surface kind.
fn kinds(s: &Solid) -> BTreeMap<String, usize> {
    let mut kinds = BTreeMap::new();
    for f in s.faces() {
        let k = s.face(f).map(|r| format!("{:?}", r.kind()).split([' ', '{', '(']).next().unwrap_or("").to_string()).unwrap_or_default();
        *kinds.entry(k).or_insert(0usize) += 1;
    }
    kinds
}

/// The case's `thread` line: its section, start frame, lead and taper as the case program has them.
fn thread() -> Result<Solid> {
    let (tau, tan5, tan20) = (std::f64::consts::TAU, deg(5.0).tan(), deg(20.0).tan());
    let (r0, w) = (6.0 - tau * tan5, |u: f64| std::f64::consts::FRAC_PI_2 - u * tan20);
    let (a, b) = (r0 - 2.5, r0 + 2.5);
    let section = Profile::polygon(&[[a, -w(-2.5)], [b, -w(2.5)], [b, w(2.5)], [a, w(-2.5)]])?;
    let (y, z, x) = ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let start = Frame::new([-tau, 30.0, 6.0], y, z, x)?;
    screw_tapered(&start, &section, Lead::per_radian(1.0), turns(10.0), tan5)
}

/// A section turned rigidly in its meridian sweeps V = A·(r̄Θ + τΘ²/2) (w-m11): the trapezoid's area
/// A = 5π (mean width π over the 5 mm of r), its centroid's radius r̄ (the width falls with r by
/// tan 20°), Θ = 20π and τ = tan 5°.
fn exact_volume() -> f64 {
    let (pi, tan5, tan20) = (std::f64::consts::PI, deg(5.0).tan(), deg(20.0).tan());
    let r0 = 6.0 - 2.0 * pi * tan5;
    // ∫ r·w(r) dr / ∫ w(r) dr over r0 − 2.5 … r0 + 2.5, with w = π − 2(r − r0)·tan 20°
    let (area, moment) = (5.0 * pi, r0 * 5.0 * pi - 2.0 * tan20 * (2.0 * 2.5 * 2.5 * 2.5 / 3.0));
    let theta = 20.0 * pi;
    area * (moment / area * theta + tan5 * theta * theta / 2.0)
}

/// Each engine's thread against the exact volume: printed, for the gap on the whole case
/// (run with `--ignored --nocapture`).
#[test]
#[ignore = "diagnostic: prints each engine's thread against the exact volume"]
fn the_spiroid_thread_of_each_engine_against_its_exact_volume() {
    let v = exact_volume();
    println!("exact V {v:?}");
    for engine in [Engine::Native, Engine::Cadrs] {
        force_op("screw_tapered", engine);
        let made = thread();
        force(Engine::Both);
        match made {
            Ok(s) => println!(
                "{engine:?}: built_by {} V {:?} (rel {:.2e}) A {:?} faces {:?} check {:?}",
                built_by(&s),
                s.volume(),
                (s.volume() - v).abs() / v,
                s.area(),
                kinds(&s),
                s.check()
            ),
            Err(e) => println!("{engine:?}: refused {:?}: {}", e.kind, e.detail),
        }
    }
}

/// The case's worm, the thread cut to the cylinder r 14, x ∈ [0, 52]: each section point is inside
/// for a 52-long window of θ, so V = 52·A·r̄ + 26·τ·A·(52 + 4π) (w-m11; ∫ξ dA = 0 by symmetry).
fn exact_worm_volume() -> f64 {
    let (pi, tan5, tan20) = (std::f64::consts::PI, deg(5.0).tan(), deg(20.0).tan());
    let r0 = 6.0 - 2.0 * pi * tan5;
    let area = 5.0 * pi;
    let rbar = (r0 * area - 2.0 * tan20 * (2.0 * 2.5 * 2.5 * 2.5 / 3.0)) / area;
    52.0 * area * rbar + 26.0 * tan5 * area * (52.0 + 4.0 * pi)
}

/// The worm of each thread engine through each boolean engine, against its exact volume
/// (run with `--ignored --nocapture`).
#[test]
#[ignore = "diagnostic: prints each engine pair's worm against the exact volume"]
fn the_spiroid_worm_of_each_engine_pair_against_its_exact_volume() {
    let v = exact_worm_volume();
    println!("exact worm V {v:?}");
    let (y, z, x) = ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    for screw in [Engine::Native, Engine::Cadrs] {
        force_op("screw_tapered", screw);
        let thread = thread();
        force(Engine::Both);
        let Ok(thread) = thread else {
            println!("thread {screw:?}: refused");
            continue;
        };
        for boolean in [Engine::Springrep, Engine::Cadrs] {
            let made = Frame::new([0.0, 30.0, 6.0], y, z, x).and_then(|f| cylinder(&f, 14.0, 52.0)).and_then(|c| {
                force_op("intersection", boolean);
                let w = thread.intersection(&c);
                force(Engine::Both);
                w
            });
            match made {
                Ok(s) => println!(
                    "thread {screw:?} intersection {boolean:?}: built_by {} V {:?} (rel {:.2e}) A {:?} faces {:?} check {:?}",
                    built_by(&s),
                    s.volume(),
                    (s.volume() - v).abs() / v,
                    s.area(),
                    kinds(&s),
                    s.check()
                ),
                Err(e) => println!("thread {screw:?} intersection {boolean:?}: refused {:?}: {}", e.kind, e.detail),
            }
        }
    }
}

/// The distance from `p` to the segment `a`–`b`, in the meridian half-plane's (ρ, ξ).
fn to_segment([px, py]: [f64; 2], [ax, ay]: [f64; 2], [bx, by]: [f64; 2]) -> f64 {
    let (dx, dy) = (bx - ax, by - ay);
    let t = (((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
    (px - ax - t * dx).hypot(py - ay - t * dy)
}

/// How far (x, y, z) on a worm side lies from the exact tapered helicoids (w-m11): its point turned
/// back to the start section for each whole turn it may lie on, the nearest of those to the
/// section's boundary; positive outside the section, negative inside.
fn helicoid_offset(p: Point3) -> f64 {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};
    let (tan5, tan20) = (deg(5.0).tan(), deg(20.0).tan());
    let r = 6.0 - TAU * tan5;
    let corners = [
        [r - 2.5, -(FRAC_PI_2 + 2.5 * tan20)],
        [r + 2.5, -(FRAC_PI_2 - 2.5 * tan20)],
        [r + 2.5, FRAC_PI_2 - 2.5 * tan20],
        [r - 2.5, FRAC_PI_2 + 2.5 * tan20],
    ];
    let (yy, zz) = (p.y - 30.0, p.z - 6.0);
    let (rho, phi) = (yy.hypot(zz), zz.atan2(yy).rem_euclid(TAU));
    let mut best = f64::INFINITY;
    for k in 0..=10_i32 {
        let theta = phi + TAU * f64::from(k);
        if theta > 20.0 * PI {
            break;
        }
        let (q0, q1) = (rho - tan5 * theta, p.x + TAU - theta);
        let q = [q0, q1];
        let edges = || corners.iter().zip(corners.iter().cycle().skip(1)).map(|(&a, &b)| (a, b));
        let d = edges().map(|(a, b)| to_segment(q, a, b)).fold(f64::INFINITY, f64::min);
        // inside the convex section: left of every edge taken counter-clockwise
        let inside = edges().all(|([ax, ay], [bx, by])| (bx - ax) * (q1 - ay) - (by - ay) * (q0 - ax) >= 0.0);
        let signed = if inside { -d } else { d };
        if signed.abs() < best.abs() {
            best = signed;
        }
    }
    best
}

/// Each engine pair's worm sides against the exact helicoids: mean, median, p99 and max of the
/// offset, and its mean sign (a systematic offset near 2e-6 mm is the whole case's gap), from
/// 12 × 12 samples of each side face pulled onto it (run with `--ignored --nocapture`).
#[test]
#[ignore = "diagnostic: prints each engine pair's worm sides against the exact helicoids"]
fn the_spiroid_worm_sides_of_each_engine_pair_against_the_exact_helicoids() {
    let (y, z, x) = ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    for screw in [Engine::Native, Engine::Cadrs] {
        force_op("screw_tapered", screw);
        let thread = thread();
        force(Engine::Both);
        let Ok(thread) = thread else { continue };
        for boolean in [Engine::Springrep, Engine::Cadrs] {
            let made = Frame::new([0.0, 30.0, 6.0], y, z, x).and_then(|f| cylinder(&f, 14.0, 52.0)).and_then(|c| {
                force_op("intersection", boolean);
                let w = thread.intersection(&c);
                force(Engine::Both);
                w
            });
            let Ok(worm) = made else {
                println!("thread {screw:?} intersection {boolean:?}: refused");
                continue;
            };
            let mut offsets = Vec::new();
            for f in worm.faces() {
                let Ok(face) = worm.face(f) else { continue };
                if matches!(face.kind(), SurfaceKind::Plane { .. }) {
                    continue;
                }
                for p in face.sample(12, 12).into_iter().flatten() {
                    if let Ok(q) = face.closest(p) {
                        offsets.push(helicoid_offset(q));
                    }
                }
            }
            let mut size: Vec<f64> = offsets.iter().map(|d| d.abs()).collect();
            size.sort_by(f64::total_cmp);
            let n = size.len();
            let at = |percent: usize| size.get(n.saturating_sub(1).saturating_mul(percent) / 100).copied().unwrap_or(f64::NAN);
            let count = f64::from(u32::try_from(n).unwrap_or(u32::MAX));
            let mean = size.iter().sum::<f64>() / count;
            let signed = offsets.iter().sum::<f64>() / count;
            println!(
                "thread {screw:?} intersection {boolean:?}: {n} samples |d| mean {mean:.3e} median {:.3e} p99 {:.3e} max {:.3e}; signed mean {signed:.3e} (+ outside)",
                at(50),
                at(99),
                at(100)
            );
        }
    }
}

/// Sensitivity to an exactly neutral input change: each engine pair's worm with the cylinder's
/// radius 14 and 14 + 1e-7 (beyond the thread's largest radius 13.447, so the exact worm is the
/// same); the volume's change, absolute and relative (run with `--ignored --nocapture`).
#[test]
#[ignore = "diagnostic: prints each engine pair's worm volume change under a neutral cylinder radius change"]
fn the_spiroid_worm_of_each_engine_pair_under_a_neutral_radius_change() {
    let (y, z, x) = ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    for screw in [Engine::Native, Engine::Cadrs] {
        force_op("screw_tapered", screw);
        let thread = thread();
        force(Engine::Both);
        let Ok(thread) = thread else { continue };
        for boolean in [Engine::Springrep, Engine::Cadrs] {
            let worm = |radius: f64| {
                Frame::new([0.0, 30.0, 6.0], y, z, x).and_then(|f| cylinder(&f, radius, 52.0)).and_then(|c| {
                    force_op("intersection", boolean);
                    let w = thread.intersection(&c);
                    force(Engine::Both);
                    w
                })
            };
            match (worm(14.0), worm(14.0 + 1e-7)) {
                (Ok(a), Ok(b)) => {
                    let dv = b.volume() - a.volume();
                    println!(
                        "thread {screw:?} intersection {boolean:?}: V(14) {:?} V(14 + 1e-7) {:?} dV {dv:.3e} (rel {:.3e})",
                        a.volume(),
                        b.volume(),
                        dv / a.volume()
                    );
                }
                (a, b) => println!("thread {screw:?} intersection {boolean:?}: refused ({} / {})", a.is_ok(), b.is_ok()),
            }
        }
    }
}
