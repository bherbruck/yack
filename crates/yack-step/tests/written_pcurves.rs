// yack: pcurves and lines as yack-step writes them, read the way a STEP reader reads them.
//! Lines written with a unit DIRECTION (any speed in the VECTOR's magnitude), periodic edges' pcurves
//! in the parameter a reader takes on their curve, and a reader that makes a foreign file's long
//! LINE vectors unit lines.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing, clippy::panic)]
use yack_p21::{File, Param};
fn reference(f: &File, id: u64, kind: &str, i: usize) -> u64 {
    f.part(id, kind).and_then(|a| a.get(i)).and_then(Param::reference).unwrap()
}

fn numbers(f: &File, id: u64, kind: &str, i: usize) -> Vec<f64> {
    let l = f.part(id, kind).and_then(|a| a.get(i)).and_then(Param::list).unwrap();
    l.iter().map(|x| x.real().unwrap()).collect()
}

/// `b`'s entities, owned, to edit and assemble again.
fn entities(b: &yack_topo::Brep) -> yack_topo::Entities {
    let p = b.parts();
    yack_topo::Entities {
        vertices: p.vertices.clone(),
        edges: p.edges.clone(),
        coedges: p.coedges.clone(),
        loops: p.loops.clone(),
        faces: p.faces.clone(),
        shells: p.shells.clone(),
        solids: p.solids.clone(),
        tolerances: Box::new(p.tolerances.clone()),
        partners: p.partners.clone(),
        beside: p.beside.clone(),
    }
}

/// A `VECTOR` as STEP reads it: its unit direction times its magnitude.
fn vector(f: &File, id: u64) -> Vec<f64> {
    let d = numbers(f, reference(f, id, "VECTOR", 1), "DIRECTION", 1);
    let n = d.iter().map(|x| x * x).sum::<f64>().sqrt();
    let m = f.part(id, "VECTOR").and_then(|a| a.get(2)).and_then(Param::real).unwrap();
    // tol: round-off of a written and read real
    assert!((n - 1.0).abs() < 1e-12, "a DIRECTION written not unit: {d:?}");
    d.iter().map(|x| x / n * m).collect()
}

/// A block with one line edge's direction made twice as long (its range halved, its affine
/// pcurves rescaled to match): written, every LINE's DIRECTION is unit, and at several
/// parameters each PCURVE of that edge on a PLANE gives the LINE's own point, as STEP reads
/// both.
#[test]
fn a_long_line_direction_keeps_its_pcurves_on_it() {
    use yack_geom::{Curve, Line};
    use yack_math::kernel::{Frame, Vec3};
    use yack_topo::PCurve;
    let b = yack_build::primitive::block(&Frame::WORLD, Vec3::new(4.0, 3.0, 2.0), "b");
    let b = b.unwrap();
    let mut e = entities(&b);
    let k = e.edges.iter().position(|x| matches!(x.curve, Some(Curve::Line(_))));
    let k = k.unwrap();
    let ed = &mut e.edges[k];
    let Some(Curve::Line(l)) = ed.curve.clone() else { unreachable!() };
    ed.curve = Some(Curve::Line(Line { origin: l.origin, dir: l.dir * 2.0 }));
    ed.range = (ed.range.0 / 2.0, ed.range.1 / 2.0);
    for c in e.coedges.iter_mut().filter(|c| c.edge.index() == k) {
        if let PCurve::Affine { origin, dir } = c.pcurve {
            c.pcurve = PCurve::Affine { origin, dir: dir * 2.0 };
        }
    }
    let long = yack_topo::Brep::from_parts(e).unwrap();
    let text = yack_step::write(&long, "long").unwrap();
    let f = yack_p21::parse(&text).unwrap();
    let mut checked = 0;
    for (&id, ent) in &f.entities {
        if ent.is("LINE") {
            vector(&f, reference(&f, id, "LINE", 2));
        }
        let Some(sc) = ent.part("SURFACE_CURVE") else { continue };
        let c3 = sc.get(1).and_then(Param::reference).unwrap();
        if f.part(c3, "LINE").is_none() {
            continue;
        }
        let o = numbers(&f, reference(&f, c3, "LINE", 1), "CARTESIAN_POINT", 1);
        let v = vector(&f, reference(&f, c3, "LINE", 2));
        let speed = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        if (speed - 2.0).abs() > 1e-12 {
            // tol: round-off (only the lengthened edge's line has speed 2)
            continue;
        }
        for pc in sc.get(2).and_then(Param::list).unwrap().iter().filter_map(Param::reference) {
            let s = reference(&f, pc, "PCURVE", 1);
            let Some(pl) = f.part(s, "PLANE") else { continue };
            let ax = pl.get(1).and_then(Param::reference).unwrap();
            let at = |i: usize| -> Vec<f64> {
                let r = reference(&f, ax, "AXIS2_PLACEMENT_3D", i);
                let kind = if i == 1 { "CARTESIAN_POINT" } else { "DIRECTION" };
                numbers(&f, r, kind, 1)
            };
            let (po, z, x) = (at(1), at(2), at(3));
            let y = [
                z[1] * x[2] - z[2] * x[1],
                z[2] * x[0] - z[0] * x[2],
                z[0] * x[1] - z[1] * x[0],
            ];
            let rep = reference(&f, pc, "PCURVE", 2);
            let items = f.part(rep, "DEFINITIONAL_REPRESENTATION").and_then(|a| a.get(1));
            let c2 = items.and_then(Param::list).unwrap().iter().find_map(Param::reference);
            let c2 = c2.unwrap();
            if f.part(c2, "LINE").is_none() {
                continue;
            }
            let q = numbers(&f, reference(&f, c2, "LINE", 1), "CARTESIAN_POINT", 1);
            let w = vector(&f, reference(&f, c2, "LINE", 2));
            for s in [0.0, 0.25, 0.5, 1.0, 1.5] {
                let (u, vv) = (q[0] + s * w[0], q[1] + s * w[1]);
                let on_plane = (0..3).map(|i| po[i] + u * x[i] + vv * y[i]);
                let on_line = (0..3).map(|i| o[i] + s * v[i]);
                for (a, z) in on_plane.zip(on_line) {
                    // tol: round-off of a written and read real
                    assert!((a - z).abs() < 1e-9, "PCURVE off its LINE at s = {s}");
                }
            }
            checked += 1;
        }
    }
    assert_eq!(checked, 2, "the long edge's two plane pcurves");
}

/// A block's file with every LINE's VECTOR given magnitude 2 or 8√2 and its DIRECTION three
/// times too long, as a foreign writer may: read back, each line is unit with its edge's range
/// in millimetres (its vertices' distance), and the solid is the unit-line file's, 4·3·2.
#[test]
fn read_long_line_vectors_as_unit_lines() {
    use yack_geom::Curve;
    use yack_math::kernel::{Frame, Vec3};
    let b = yack_build::primitive::block(&Frame::WORLD, Vec3::new(4.0, 3.0, 2.0), "b");
    let text = yack_step::write(&b.unwrap(), "b").unwrap();
    let f = yack_p21::parse(&text).unwrap();
    let mut long = text.clone();
    for (n, (&id, _)) in f.entities.iter().filter(|(_, e)| e.is("LINE")).enumerate() {
        let v = reference(&f, id, "LINE", 2);
        let d = reference(&f, v, "VECTOR", 1);
        let c = numbers(&f, d, "DIRECTION", 1);
        let m = if n % 2 == 0 { "2.".to_string() } else { format!("{:?}", 8.0 * 2f64.sqrt()) };
        let tripled = c.iter().map(|x| format!("{:?}", 3.0 * x)).collect::<Vec<_>>().join(",");
        long = long.replace(&format!("#{v}=VECTOR('',#{d},1.);"), &format!("#{v}=VECTOR('',#{d},{m});"));
        let line = text.lines().find(|l| l.starts_with(&format!("#{d}=DIRECTION("))).unwrap();
        long = long.replace(line, &format!("#{d}=DIRECTION('',({tripled}));"));
    }
    assert_ne!(long, text);
    let (unit, read) = (yack_step::read_part(text.as_bytes(), "b").unwrap(), yack_step::read_part(long.as_bytes(), "b").unwrap());
    for e in read.edge_ids() {
        let ed = read.edge(e);
        let Some(Curve::Line(l)) = &ed.curve else { continue };
        // tol: round-off of a written and read real
        assert!((l.dir.norm() - 1.0).abs() < 1e-12, "a read line not unit: {:?}", l.dir);
        let (a, z) = (read.vertex(ed.start).point, read.vertex(ed.end).point);
        // tol: round-off of a written and read real
        assert!(((ed.range.1 - ed.range.0).abs() - a.dist(z)).abs() < 1e-9, "a range not in mm");
    }
    let (vu, vl) = (yack_measure::volume(&unit), yack_measure::volume(&read));
    // tol: round-off of a closed-form volume
    assert!((vu - 24.0).abs() < 1e-9 && (vl - vu).abs() < 1e-9, "volumes {vu} and {vl}");
}

/// A 2-D curve record at a reader's parameter: a `LINE`, or a B-spline (non-rational here).
fn uv_at(f: &File, id: u64, t: f64) -> [f64; 2] {
    if f.part(id, "LINE").is_some() {
        let q = numbers(f, reference(f, id, "LINE", 1), "CARTESIAN_POINT", 1);
        let w = vector(f, reference(f, id, "LINE", 2));
        return [q[0] + t * w[0], q[1] + t * w[1]];
    }
    let a = f.part(id, "B_SPLINE_CURVE_WITH_KNOTS").unwrap();
    let deg = usize::try_from(a.get(1).and_then(Param::int).unwrap()).unwrap();
    let pts = a.get(2).and_then(Param::list).unwrap().iter().filter_map(Param::reference);
    let ctrl: Vec<yack_math::kernel::Point3> = pts
        .map(|p| numbers(f, p, "CARTESIAN_POINT", 1))
        .map(|c| yack_math::kernel::Point3::new(c[0], c[1], 0.0))
        .collect();
    let (m, k) = (numbers(f, id, "B_SPLINE_CURVE_WITH_KNOTS", 6), numbers(f, id, "B_SPLINE_CURVE_WITH_KNOTS", 7));
    let knots = m.iter().zip(&k).flat_map(|(&m, &k)| std::iter::repeat_n(k, m as usize)).collect();
    let c = yack_geom::NurbsCurve::new(deg, knots, ctrl, None).unwrap();
    let p = c.eval(t);
    [p.x, p.y]
}

/// A cylinder whose top circle the kernel runs a period on, `(2π, 4π)` (its pcurves moved to
/// match): written, each PCURVE of that circle read where a STEP reader reads the circle, at
/// its start vertex's angle in `[0, 2π)` on, gives the circle's own point, on the plane and on
/// the cylinder (whose STEP parameters are the kernel's).
#[test]
fn a_circle_run_a_period_on_keeps_its_pcurves_on_it() {
    use yack_geom::Curve;
    use yack_math::kernel::Frame;
    use yack_topo::PCurve;
    use std::f64::consts::TAU;
    let b = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 3.0, "c").unwrap();
    let mut e = entities(&b);
    let top = |x: &yack_topo::Edge| match &x.curve {
        Some(Curve::Circle(c)) => c.frame.origin.z > 1.0,
        _ => false,
    };
    let k = e.edges.iter().position(top).unwrap();
    let ed = &mut e.edges[k];
    ed.range = (ed.range.0 + TAU, ed.range.1 + TAU);
    for c in e.coedges.iter_mut().filter(|c| c.edge.index() == k) {
        if let PCurve::Affine { origin, dir } = c.pcurve {
            c.pcurve = PCurve::Affine { origin: origin - dir * TAU, dir };
        }
    }
    let on = yack_topo::Brep::from_parts(e).unwrap();
    let text = yack_step::write(&on, "on").unwrap();
    let f = yack_p21::parse(&text).unwrap();
    let place = |ax: u64| -> [Vec<f64>; 4] {
        let o = numbers(&f, reference(&f, ax, "AXIS2_PLACEMENT_3D", 1), "CARTESIAN_POINT", 1);
        let z = numbers(&f, reference(&f, ax, "AXIS2_PLACEMENT_3D", 2), "DIRECTION", 1);
        let x = numbers(&f, reference(&f, ax, "AXIS2_PLACEMENT_3D", 3), "DIRECTION", 1);
        let y = vec![z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
        [o, x, y, z]
    };
    let mut checked = 0_usize;
    for (&id, ent) in &f.entities {
        if !ent.is("EDGE_CURVE") {
            continue;
        }
        let g = reference(&f, id, "EDGE_CURVE", 3);
        let Some(sc) = f.part(g, "SURFACE_CURVE").or_else(|| f.part(g, "SEAM_CURVE")) else { continue };
        let c3 = sc.get(1).and_then(Param::reference).unwrap();
        let Some(ci) = f.part(c3, "CIRCLE") else { continue };
        let [o, x, y, _] = place(ci.get(1).and_then(Param::reference).unwrap());
        if o[2] < 1.0 {
            continue;
        }
        let r = ci.get(2).and_then(Param::real).unwrap();
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(p, q)| p * q).sum::<f64>();
        // A vertex's angle in [0, 2π), as a reader takes it (a hair below 2π is 0).
        let angle = |k: usize| {
            let v = reference(&f, reference(&f, id, "EDGE_CURVE", k), "VERTEX_POINT", 1);
            let p = numbers(&f, v, "CARTESIAN_POINT", 1);
            let d: Vec<f64> = (0..3).map(|i| p[i] - o[i]).collect();
            let t = dot(&d, &y).atan2(dot(&d, &x)).rem_euclid(TAU);
            if TAU - t < 1e-9 { 0.0 } else { t } // tol: round-off of an angle
        };
        let (t0, t1) = (angle(1), angle(2));
        let run = if t1 > t0 { t1 - t0 } else { t1 + TAU - t0 };
        let circle = |t: f64| -> Vec<f64> { (0..3).map(|i| o[i] + r * (t.cos() * x[i] + t.sin() * y[i])).collect() };
        for pc in sc.get(2).and_then(Param::list).unwrap().iter().filter_map(Param::reference) {
            let s = reference(&f, pc, "PCURVE", 1);
            let rep = reference(&f, pc, "PCURVE", 2);
            let items = f.part(rep, "DEFINITIONAL_REPRESENTATION").and_then(|a| a.get(1));
            let c2 = items.and_then(Param::list).unwrap().iter().find_map(Param::reference).unwrap();
            for i in 0..=8 {
                let t = t0 + run * f64::from(i) / 8.0;
                let uv = uv_at(&f, c2, t);
                let on_surface: Vec<f64> = if let Some(pl) = f.part(s, "PLANE") {
                    let [po, px, py, _] = place(pl.get(1).and_then(Param::reference).unwrap());
                    (0..3).map(|i| po[i] + uv[0] * px[i] + uv[1] * py[i]).collect()
                } else {
                    let cy = f.part(s, "CYLINDRICAL_SURFACE").unwrap();
                    let [co, cx, cy2, cz] = place(cy.get(1).and_then(Param::reference).unwrap());
                    let cr = cy.get(2).and_then(Param::real).unwrap();
                    let (cu, cs) = (uv[0].cos(), uv[0].sin());
                    (0..3).map(|i| co[i] + cr * (cu * cx[i] + cs * cy2[i]) + uv[1] * cz[i]).collect()
                };
                for (a, z) in on_surface.iter().zip(circle(t)) {
                    // tol: round-off of a written and read real
                    assert!((a - z).abs() < 1e-9, "PCURVE off its CIRCLE at t = {t}");
                }
            }
            checked += 1;
        }
    }
    // the top circle's plane and cylinder pcurves (two per edge, if the circle is cut in two)
    assert!(checked >= 2 && checked.is_multiple_of(2), "{checked} pcurves checked");
}
