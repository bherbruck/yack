// yack: the spindle torus, the solid a tube that reaches its own axis sweeps: the revolve of the tube circle's arc beyond the axis, between its two apexes.
//! [`spindle_torus`]: every point within `minor` of a circle of radius `major` about the frame's
//! z axis, for a tube that crosses the axis (`minor > major`). The tube sweeps the part of space
//! near the axis twice (the "lemon"), but as a set that part lies inside the outer surface (the
//! "apple"), so the solid is the revolve of the tube circle's arc on the far side of the axis,
//! from the apex at `z = −√(minor² − major²)` round the outside to the apex at `+√(…)`, closed
//! along the axis. Its one face is `tube`, as a ring torus's is; the apexes are its two poles. A
//! horn torus (`minor = major`) is the whole disc turned, its apexes one pole at the centre.

use std::f64::consts::TAU;

use crate::{
    Error, Result,
    math::{Frame, Vec2},
    profile::{NamedSegment, Profile, ProfileLoop, Segment},
    sweep::revolve,
    tol,
    topo::Brep,
};

/// The spindle torus about `frame`'s z axis, named under `feature`; a horn torus (`minor` within
/// the tolerance of `major`) too. Declines (`Unsupported`) a tube centred on the axis (`major` of
/// zero: a sphere); refuses (`InvalidInput`) radii that are not positive or a tube that clears the
/// axis (`minor < major`: a ring torus).
pub fn spindle_torus(frame: &Frame, major: f64, minor: f64, feature: &str) -> Result<Brep> {
    if !(major.is_finite() && minor.is_finite()) || major < 0.0 || minor <= 0.0 {
        return Err(Error::InvalidInput("a spindle torus's radii must be positive".into()));
    }
    if major <= tol::LINEAR {
        return Err(Error::Unsupported("a tube centred on its axis is a sphere".into()));
    }
    if minor < major {
        return Err(Error::InvalidInput("a tube that clears its axis is a ring torus".into()));
    }
    let apex = (minor * minor - major * major).sqrt();
    let plane = Frame::new(frame.origin, -frame.y, frame.x)?;
    if apex <= tol::LINEAR {
        // A horn torus: the tube circle touches the axis at the one point where both apexes meet.
        // The solid is the whole disc turned about the axis, its meridian the whole circle drawn
        // from that point round and back, in two halves: the point is a corner on the axis (the
        // one pole of both faces, where every meridian passes), the far point the ring between.
        let half = |start: f64| {
            NamedSegment::new(Segment::Arc { center: Vec2::new(major, 0.0), radius: major, start, sweep: std::f64::consts::PI }, "tube")
        };
        let horn = Profile { loops: vec![ProfileLoop { segments: vec![half(std::f64::consts::PI), half(0.0)] }] };
        return revolve(&horn, &plane, frame.origin, frame.z, TAU, feature);
    }
    // In the meridian (x out from the axis, y along it): the tube circle about (major, 0), from the
    // lower apex counter-clockwise round its far side to the upper one, then down the axis.
    let to_apex = apex.atan2(-major);
    let meridian = Profile {
        loops: vec![ProfileLoop {
            segments: vec![
                NamedSegment::new(Segment::Arc { center: Vec2::new(major, 0.0), radius: minor, start: -to_apex, sweep: 2.0 * to_apex }, "tube"),
                NamedSegment::new(Segment::Line { a: Vec2::new(0.0, apex), b: Vec2::new(0.0, -apex) }, "axis"),
            ],
        }],
    };
    revolve(&meridian, &plane, frame.origin, frame.z, TAU, feature)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;
    use std::f64::consts::PI;

    /// The apple's volume and area in closed form, by Pappus over the arc's region and the arc:
    /// the region (the disc less the segment cut off by the axis) and its centroid, the arc and its.
    fn apple(r: f64, a: f64) -> (f64, f64) {
        let h = (a * a - r * r).sqrt();
        let phi = h.atan2(-r); // half the arc's angle, measured from +x
        // Arc of angle 2φ about (r, 0): length 2aφ, centroid ρ = r + a·sin φ/φ.
        let area = 2.0 * PI * (2.0 * a * phi) * (r + a * phi.sin() / phi);
        // The region: the sector of angle 2φ plus the triangle to the chord on the axis.
        let sector = a * a * phi;
        let sector_x = r + 2.0 * a * phi.sin() / (3.0 * phi);
        let tri = r * h; // centre–apex–apex: ½·2h·r, its centroid at ρ = r/3
        let region = sector + tri;
        let x = (sector * sector_x + tri * (r / 3.0)) / region;
        (2.0 * PI * x * region, area)
    }

    #[test]
    fn a_horn_torus_is_the_disc_turned_about_the_axis_it_touches() {
        // Major = minor = 3: by Pappus, the disc of radius 3 whose centroid runs round a circle of
        // radius 3 sweeps V = 2π·3·π3² = 54π², and its circle of length 2π·3, A = 2π·3·2π·3 = 36π².
        let f = Frame::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let s = spindle_torus(&f, 3.0, 3.0, "t").unwrap();
        let (v, a) = (crate::measure::volume(&s), crate::measure::area(&s));
        assert!((v - 54.0 * PI * PI).abs() <= 1e-9 * v, "volume {v} against {}", 54.0 * PI * PI);
        assert!((a - 36.0 * PI * PI).abs() <= 1e-9 * a, "area {a} against {}", 36.0 * PI * PI);
        assert!(crate::check::check(&s).is_empty(), "{:?}", crate::check::check(&s));
        // The two halves of the tube, meeting along the ring at the far side and at the pole.
        assert_eq!(s.face_ids().count(), 2);
        assert!(s.face_ids().all(|g| s.face(g).names.iter().any(|n| n.face == "tube")));
    }

    #[test]
    fn a_spindle_torus_is_the_apple() {
        let f = Frame::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let s = spindle_torus(&f, 3.0, 5.0, "t").unwrap();
        let (v, a) = apple(3.0, 5.0);
        let (mv, ma) = (crate::measure::volume(&s), crate::measure::area(&s));
        assert!((mv - v).abs() <= 1e-9 * v, "volume {mv} against {v}");
        assert!((ma - a).abs() <= 1e-9 * a, "area {ma} against {a}");
        assert!(s.face_ids().all(|g| s.face(g).names.iter().any(|n| n.face == "tube")));
    }

    #[test]
    fn the_lemon_revolves_exactly_with_its_centre_across_the_axis() {
        // The arc of the circle about (−R, 0) of radius r on the axis's far side from its centre,
        // between the apexes (0, ±h), h = √(r² − R²), closed along the axis: the lemon. With the
        // half angle α = acos(R/r), Pappus over the circular segment (area r²α − R·h, centroid
        // 2h³/(3·area) from the circle's centre) and over the arc (length 2rα, centroid h/α from it).
        let (big_r, r) = (2.0_f64, 4.0_f64);
        let h = (r * r - big_r * big_r).sqrt();
        let alpha = (big_r / r).acos();
        let meridian = Profile {
            loops: vec![ProfileLoop {
                segments: vec![
                    NamedSegment::new(Segment::Arc { center: Vec2::new(-big_r, 0.0), radius: r, start: -alpha, sweep: 2.0 * alpha }, "skin"),
                    NamedSegment::new(Segment::Line { a: Vec2::new(0.0, h), b: Vec2::new(0.0, -h) }, "axis"),
                ],
            }],
        };
        let f = Frame::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let plane = Frame::new(f.origin, -f.y, f.x).unwrap();
        let s = revolve(&meridian, &plane, f.origin, f.z, TAU, "l").unwrap();
        assert!(crate::check::check(&s).is_empty(), "{:?}", crate::check::check(&s));
        let seg = r * r * alpha - big_r * h;
        let v = 2.0 * PI * (2.0 * h.powi(3) / (3.0 * seg) - big_r) * seg;
        let a = 4.0 * PI * r * (h - big_r * alpha);
        let (mv, ma) = (crate::measure::volume(&s), crate::measure::area(&s));
        assert!((mv - v).abs() <= 1e-9 * v, "volume {mv} against {v}");
        assert!((ma - a).abs() <= 1e-9 * a, "area {ma} against {a}");
    }

    #[test]
    fn rings_and_spheres_are_not_spindles() {
        let f = Frame::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        assert!(matches!(spindle_torus(&f, 0.0, 5.0, "t"), Err(Error::Unsupported(_))));
        assert!(matches!(spindle_torus(&f, 5.0, 3.0, "t"), Err(Error::InvalidInput(_))));
    }
}
