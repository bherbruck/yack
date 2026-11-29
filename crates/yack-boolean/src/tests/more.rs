// yack: springrep boolean unit tests, continued (moved out of tests.rs for the file-size cap).
// Adapted from springrep@a03e8a1 src/boolean/tests.rs (MIT, (c) 2026 Springcraft, Inc.).
// Changes: moved verbatim from the end of boolean/tests.rs into this child module; then to yack-boolean (M3 W8), paths and visibility only.
use super::*;
use crate::bounds::face_bbox;

/// Solids whose faces bulge past their own edges: a ball and a ring turned off the axes, a spline
/// profile turned part way round an axis, and a ball stretched into a spline surface.
fn bulging() -> Vec<Brep> {
    use crate::{primitive, profile::PointsInterp};
    let tilted = Frame::new(
        Vec3::new(1.0, -2.0, 0.5),
        Vec3::new(0.3, -0.5, 0.8),
        Vec3::new(1.0, 0.2, 0.0),
    )
    .unwrap();
    let outline = [
        Vec2::new(2.0, 0.0),
        Vec2::new(4.5, 1.0),
        Vec2::new(3.0, 2.5),
        Vec2::new(5.0, 4.0),
        Vec2::new(2.5, 5.0),
        Vec2::new(1.5, 2.5),
    ];
    let wavy = Profile::points(&outline, PointsInterp::PeriodicSpline, "w").unwrap();
    let plane = Frame::new(tilted.origin, -tilted.y, tilted.x).unwrap();
    let ball = primitive::sphere(&tilted, 2.0, "s").unwrap();
    vec![
        primitive::torus(&tilted, 3.0, 1.0, "t").unwrap(),
        revolve(&wavy, &plane, tilted.origin, tilted.z, 2.2, "r").unwrap(),
        // affine-ball fixture: edit::affine's stretch of the ball above, proven by w-h4-9.
        fixture("affine-ball"),
        ball,
    ]
}

#[test]
fn a_faces_box_holds_every_point_of_the_face() {
    let fine = crate::mesh::MeshOptions {
        linear: 0.002,
        angular: 0.05,
    };
    for b in bulging() {
        let m = crate::mesh::tessellate(&b, &fine).unwrap();
        for (f, range) in &m.faces {
            let dom = face_domain(&b, *f);
            let bb = face_bbox(&dom);
            for t in &m.triangles[range.clone()] {
                for &i in t {
                    let q = m.positions[i as usize];
                    let out = (0..3)
                        .map(|k| (bb.min[k] - q[k]).max(q[k] - bb.max[k]))
                        .fold(0.0, f64::max);
                    assert!(
                        out <= 1e-9,
                        "{} face: {q:?} is {out} outside {bb:?}",
                        dom.surface.kind()
                    );
                }
            }
        }
    }
}

// A rod lying along a box's face touches it along a line, from the box's side in: the result keeps
// the line as a slit inside the face, a loop that runs along an edge and back and encloses nothing.
// Whether that face lies along its surface's normal or against it, the slit must not be judged by
// the way it runs. The solids touch only along the line, so the union is both volumes.
#[test]
fn a_rod_lying_along_either_face_of_a_box_unites_with_it() {
    let base = block([0.0; 3], [20.0, 10.0, 10.0]);
    // Radius 2 along x from the box's side x = 0, on its top (axis at z = 12) or under its
    // bottom (axis at z = -2).
    for z in [12.0, -2.0] {
        let bar = rod([0.0, 5.0, z], [1.0, 0.0, 0.0], 2.0, 10.0);
        let u = union(&base, &bar).unwrap();
        let issues = crate::check::check(&u);
        assert!(issues.is_empty(), "z = {z}: {issues:?}");
        let want = 2000.0 + PI * 4.0 * 10.0;
        assert!((measure::volume(&u) - want).abs() < 1e-6, "z = {z}");
    }
}

// A cube [-5, 5] x [-5, 5] x [-10, 0] cut by the plane through the origin with normal (0, -1e-6, 1):
// above it lies the wedge between the plane and the cube's top face, a triangle 5 deep and 5e-6
// thick at its edge, 10 long. Closed forms: wedge = ½ · 5 · 5e-6 · 10 = 1.25e-4 mm³, the rest 1000 less that.
#[test]
fn a_wedge_a_millionth_steep_is_split_off_whole() {
    let cube = block([-5.0, -5.0, -10.0], [5.0, 5.0, 0.0]);
    let (front, back) = crate::split(&cube, Point3::ZERO, Vec3::new(0.0, -1e-6, 1.0)).unwrap();
    let wedge = 0.5 * 5.0 * 5e-6 * 10.0;
    let (vf, vb) = (measure::volume(&front), measure::volume(&back));
    assert!((vf - wedge).abs() < 1e-9, "front {vf} against {wedge}; back {vb}");
    assert!((vb - (1000.0 - wedge)).abs() < 1e-9, "back {vb} against {}", 1000.0 - wedge);
    assert!(crate::check::check(&front).is_empty() && crate::check::check(&back).is_empty());
}

// Two rods of one radius whose axes cross exactly at both rods' end discs, as the tubes round a concave
// corner are: along x from 0 and along y from 0. Closed forms with r the radius and lengths L: the
// rods overlap in a quarter of a Steinmetz solid, 4/3 r³; the union loses, from each rod's surface, the
// part inside the other: the lateral 2 r² and the half of the end disc inside, π r² / 2.
#[test]
fn rods_of_one_radius_crossing_at_their_ends_unite_to_the_closed_form() {
    let (r, lx, ly) = (1.9085504644368492, 5.570341544402837, 5.221303402488591);
    let a = rod([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], r, lx);
    let b = rod([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], r, ly);
    let u = union(&a, &b).unwrap();
    let want_v = PI * r * r * (lx + ly) - 4.0 / 3.0 * r * r * r;
    let want_a = 2.0 * PI * r * (lx + ly) + 4.0 * PI * r * r - 4.0 * r * r - PI * r * r;
    let (v, s) = (measure::volume(&u), measure::area(&u));
    assert!(crate::check::check(&u).is_empty(), "invalid: {:?}", crate::check::check(&u));
    assert!(
        (v - want_v).abs() <= 1e-9 * want_v && (s - want_a).abs() <= 1e-9 * want_a,
        "V {v} against {want_v} (off {:e}); A {s} against {want_a} (off {:e})",
        v - want_v,
        s - want_a
    );
}
// A rod and a ball of its radius centred on the rod's end disc, which touch along the rod's end circle.
// Closed forms: the ball's far half is covered by the rod, its near half adds 2/3 π r³ and a hemisphere
// 2 π r²; the end disc, inside, goes. So V = π r² L + 2/3 π r³ and A = 2 π r L + π r² (far disc) + 2 π r².
#[test]
fn a_ball_of_the_rods_radius_at_its_end_unites_to_the_closed_form() {
    let (r, l) = (1.9085504644368492, 5.570341544402837);
    let a = rod([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], r, l);
    let ball = crate::primitive::sphere(&Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(), r, "s").unwrap();
    let u = union(&a, &ball).unwrap();
    let want_v = PI * r * r * l + 2.0 / 3.0 * PI * r * r * r;
    let want_a = 2.0 * PI * r * l + PI * r * r + 2.0 * PI * r * r;
    let (v, s) = (measure::volume(&u), measure::area(&u));
    assert!(
        crate::check::check(&u).is_empty() && (v - want_v).abs() <= 1e-9 * want_v && (s - want_a).abs() <= 1e-9 * want_a,
        "rod+ball: V {v} against {want_v} (off {:e}); A {s} against {want_a} (off {:e}); issues {}",
        v - want_v,
        s - want_a,
        crate::check::check(&u).len()
    );
}

// The two crossing rods and a ball of their radius at the crossing, which touches each along an end circle.
// The ball adds the quarter of it outside both rods (x < 0 and y < 0): π r³ / 3; the surface is unchanged
// (the quarter's sphere replaces two half end discs, π r² / 2 each, with π r²).
#[test]
fn a_ball_at_the_crossing_of_two_rods_adds_a_quarter_ball_and_no_area() {
    let (r, lx, ly) = (1.9085504644368492, 5.570341544402837, 5.221303402488591);
    let a = rod([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], r, lx);
    let b = rod([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], r, ly);
    let ball = crate::primitive::sphere(&Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(), r, "s").unwrap();
    let u = union_all(&[&a, &b, &ball]).unwrap();
    let want_v = PI * r * r * (lx + ly) - 4.0 / 3.0 * r * r * r + PI * r * r * r / 3.0;
    let want_a = 2.0 * PI * r * (lx + ly) + 4.0 * PI * r * r - 4.0 * r * r - PI * r * r;
    let (v, s) = (measure::volume(&u), measure::area(&u));
    assert!(
        crate::check::check(&u).is_empty() && (v - want_v).abs() <= 1e-9 * want_v && (s - want_a).abs() <= 1e-9 * want_a,
        "two rods+ball: V {v} against {want_v} (off {:e}); A {s} against {want_a} (off {:e}); issues {}",
        v - want_v,
        s - want_a,
        crate::check::check(&u).len()
    );
}

// Three rods of one radius along +x, +y and -z from one point, and a ball of their radius there: by
// inclusion and exclusion, V = π r² (L1 + L2 + L3) - 3 · 4/3 r³ + (2 - √2) r³ + π r³ / 6, the last the
// eighth of the ball outside all three rods (x < 0, y < 0, z > 0), the (2 - √2) r³ the eighth of the Steinmetz tricylinder.
#[test]
fn three_rods_and_a_ball_at_a_corner_unite_to_the_closed_form_volume() {
    let (r, lx, ly, lz) = (1.9085504644368492, 5.570341544402837, 5.221303402488591, 5.127732727355324);
    let a = rod([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], r, lx);
    let b = rod([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], r, ly);
    let c = rod([0.0, 0.0, 0.0], [0.0, 0.0, -1.0], r, lz);
    let ball = crate::primitive::sphere(&Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(), r, "s").unwrap();
    let u = union_all(&[&a, &b, &c, &ball]).unwrap();
    let want = PI * r * r * (lx + ly + lz) - 4.0 * r * r * r + (2.0 - 2f64.sqrt()) * r * r * r + PI * r * r * r / 6.0;
    let v = measure::volume(&u);
    assert!(
        crate::check::check(&u).is_empty() && (v - want).abs() <= 1e-9 * want,
        "three rods+ball: V {v} against {want} (off {:e}); issues {}",
        v - want,
        crate::check::check(&u).len()
    );
}

// Two solid tori of one minor radius and parallel axes whose centre circles touch (axes 12 apart, majors 2.5
// and 14.5, minor 1.5): the tube of one is tangent to the tube of the other along one meridian circle, and
// the solids otherwise cross. The union must be valid and hold at least the larger torus and at most the sum
// of the two (V = 2 π² R r²: 2.5 -> 2 π² · 2.5 · 2.25; 14.5 -> 2 π² · 14.5 · 2.25).
#[test]
fn tori_tangent_along_a_meridian_unite_to_a_valid_solid_between_the_bounds() {
    let (r, small, large) = (1.5, 2.5, 14.5);
    let a = crate::primitive::torus(&Frame::new(Vec3::new(0.0, 0.0, 0.0), Vec3::Z, Vec3::X).unwrap(), small, r, "a").unwrap();
    let b = crate::primitive::torus(&Frame::new(Vec3::new(large - small, 0.0, 0.0), Vec3::Z, Vec3::X).unwrap(), large, r, "b").unwrap();
    let u = union(&a, &b);
    let v = u.as_ref().map_or(f64::NAN, measure::volume);
    let (va, vb) = (2.0 * PI * PI * small * r * r, 2.0 * PI * PI * large * r * r);
    assert!(u.is_ok(), "union refused: {:?}", u.as_ref().err());
    let issues = u.as_ref().map_or(0, |u| crate::check::check(u).len());
    assert!(issues == 0 && v >= vb - 1e-6 && v <= va + vb + 1e-6, "valid {issues} issues; V {v} against between {vb} and {}", va + vb);
}
