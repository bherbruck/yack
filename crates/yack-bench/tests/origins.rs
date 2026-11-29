// yack: History origins checked against geometry: a face kept or split from an operand face lies on it
// (the audit computes, so it lives here, beside the bench's case programs, not in the facade).
use yack::prelude::*;
use yack::{Change, FaceOrigin};

/// An operand as the audit takes it: in place, or moved by the op (a swept tool, whose faces end
/// where its motion leaves them).
#[derive(Clone, Copy)]
enum Placed<'a> {
    InPlace(&'a Solid),
    Moved(&'a Solid),
}

/// Every face History calls kept or split from an operand face lies on that face (a wrong origin
/// is worse than none): its surface kind is the operand face's (a plane's normal equal), its box is
/// inside that face's box, and a grid of its points, pulled onto it, lies on the operand face with
/// the same normal. A face of a moved operand is only checked to be congruent: the same kind, and a
/// box no larger along any axis. One finding per line.
fn origins_lie_on_their_faces(result: &Solid, inputs: &[Placed]) -> Result<Vec<String>> {
    let h = result.history();
    let mut out = Vec::new();
    for f in result.faces() {
        if !matches!(h.change(f), Some(Change::Kept | Change::Split)) {
            continue;
        }
        let here = result.face(f)?;
        for o in h.origins(f) {
            let FaceOrigin::Operand { operand, face } = o else { continue };
            let Some(&placed) = inputs.get(usize::from(*operand)) else {
                out.push(format!("{f}: no operand {operand}"));
                continue;
            };
            let (s, moved) = match placed {
                Placed::InPlace(s) => (s, false),
                Placed::Moved(s) => (s, true),
            };
            let there = s.face(*face)?;
            let (a, b) = (here.bbox(), there.bbox());
            let tol = 1e-6;
            if moved {
                let (da, db) = (a.max - a.min, b.max - b.min);
                if std::mem::discriminant(&here.kind()) != std::mem::discriminant(&there.kind()) {
                    out.push(format!("{f}: {:?} against moved operand {operand} {face}'s {:?}", here.kind(), there.kind()));
                }
                if da.x > db.x + tol || da.y > db.y + tol || da.z > db.z + tol {
                    out.push(format!("{f}: box size {da:?} is larger than moved operand {operand} {face}'s {db:?}"));
                }
                continue;
            }
            if !same_surface_kind(here.kind(), there.kind()) {
                out.push(format!("{f}: {:?} against {face}'s {:?}", here.kind(), there.kind()));
            }
            let outside = a.min.x < b.min.x - tol || a.min.y < b.min.y - tol || a.min.z < b.min.z - tol
                || a.max.x > b.max.x + tol || a.max.y > b.max.y + tol || a.max.z > b.max.z + tol;
            if outside {
                out.push(format!("{f}: box {a:?} is not inside {face}'s {b:?}"));
            }
            for p in here.sample(5, 5).into_iter().flatten() {
                let q = here.closest(p)?;
                let off = (there.closest(q)? - q).length();
                if off > tol {
                    out.push(format!("{f}: its point {q:?} is {off} off {face}"));
                    break;
                }
                if let (Some(n), Some(m)) = (here.normal_at(q), there.normal_at(q))
                    && n.dot(m) < 1.0 - 1e-9
                {
                    out.push(format!("{f}: its normal {n:?} at {q:?} is not {face}'s {m:?}"));
                    break;
                }
            }
        }
    }
    Ok(out)
}

/// The same kind of surface: equal normals for planes, the same variant otherwise.
fn same_surface_kind(a: SurfaceKind, b: SurfaceKind) -> bool {
    match (a, b) {
        (SurfaceKind::Plane { normal: n }, SurfaceKind::Plane { normal: m }) => n.dot(m) > 1.0 - 1e-12,
        _ => std::mem::discriminant(&a) == std::mem::discriminant(&b),
    }
}

/// brep-bench parts/pocketed-tray up to its last union: the tray with three standoffs, and the
/// fourth standoff.
fn tray_before_its_last_standoff() -> Result<(Solid, Solid)> {
    let tray = block(&Frame::at([-36.0, 0.0, -24.0]), [72.0, 16.0, 48.0])?;
    let tray = tray.difference(&block(&Frame::at([-33.0, 0.0, -21.0]), [66.0, 13.0, 42.0])?)?;
    let standoff = |x: f64, z: f64| -> Result<Solid> {
        let f = Frame::new([x, 5.0, z], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])?;
        cylinder(&f, 5.0, 8.0)?.difference(&cylinder(&f, 2.0, 8.0)?)
    };
    let mut t = tray;
    for [x, z] in [[26.0, 14.0], [-26.0, 14.0], [-26.0, -14.0]] {
        t = t.union(&standoff(x, z)?)?;
    }
    Ok((t, standoff(26.0, -14.0)?))
}

/// The tray's last union: every face has an origin (the split pocket floor's neighbours among
/// them, named by the innermost of the boxes sharing a name), and every kept or split face lies
/// on the operand face it names.
#[test]
fn a_tray_with_standoffs_keeps_each_face_on_the_face_it_names() -> Result<()> {
    let (tray, last) = tray_before_its_last_standoff()?;
    let s = tray.union(&last)?;
    let h = s.history();
    let unnamed: Vec<_> = s.faces().into_iter().filter(|&f| h.origins(f).is_empty()).collect();
    assert!(unnamed.is_empty(), "faces without an origin: {unnamed:?}");
    let found = origins_lie_on_their_faces(&s, &[Placed::InPlace(&tray), Placed::InPlace(&last)])?;
    assert!(found.is_empty(), "union:\n{}", found.join("\n"));
    Ok(())
}

/// brep-bench cnc/pocket-with-an-island's last cut (the four drilled holes) after its pocket and
/// bore: the island's top keeps its origin, and every kept or split face lies on the operand face
/// it names. Slow (the whole program): run with `--ignored`.
#[test]
#[ignore = "slow: the whole cnc program"]
fn a_pocketed_island_keeps_each_face_on_the_face_it_names() -> Result<()> {
    let intervals = |y: f64| {
        let inset = |d: f64| 32.0 - (49.0 - d * d).sqrt();
        let left = if y < 32.0 { inset(32.0 - y) } else if y > 78.0 { inset(y - 78.0) } else { 25.0 };
        let off = (y - 55.0).abs();
        let half = (400.0 - off * off).max(0.0).sqrt();
        if off < 20.0 { vec![(left, 60.0 - half), (60.0 + half, 160.0 - left)] } else { vec![(left, 160.0 - left)] }
    };
    let wall = Loop::polygon(&[[80.0, 25.0], [135.0, 25.0], [135.0, 85.0], [25.0, 85.0], [25.0, 25.0]])?.rounded(7.0)?;
    let mut pocket = Toolpath::starting_at([0.0, 0.0, 5.0]);
    for z in [-4.0, -8.0, -12.0] {
        for y in (0..15).map(|j| 26.0 + 4.0 * f64::from(j)) {
            for (a, b) in intervals(y) {
                pocket = pocket.line_to([a, y, 5.0]).line_to([a, y, z]).line_to([b, y, z]).line_to([b, y, 5.0]);
            }
        }
        pocket = pocket.line_to([80.0, 25.0, 5.0]).along_loop(&Frame::at([0.0, 0.0, z]), &wall)?;
        pocket = pocket.line_to([80.0, 25.0, 5.0]).line_to([80.0, 55.0, 5.0]).line_to([80.0, 55.0, z]);
        pocket = pocket.turn([60.0, 55.0, z], [0.0, 0.0, -1.0], deg(360.0))?.line_to([80.0, 55.0, 5.0]);
    }
    let mut bore = Toolpath::starting_at([60.0, 55.0, 5.0]);
    for z in [-3.0, -6.0] {
        bore = bore.line_to([60.0, 55.0, z]).line_to([66.0, 55.0, z]);
        bore = bore.turn([60.0, 55.0, z], [0.0, 0.0, 1.0], deg(360.0))?.line_to([60.0, 55.0, z]);
    }
    let mut holes = Toolpath::starting_at([8.0, 8.0, 5.0]);
    for [x, y] in [[8.0, 8.0], [152.0, 8.0], [152.0, 102.0], [8.0, 102.0]] {
        holes = [5.0, -5.0, 2.0, -10.0, 2.0, -14.0, 5.0].iter().fold(holes, |h, &z| h.line_to([x, y, z]));
    }
    let plate = block(&Frame::at([0.0, 0.0, -20.0]), [160.0, 110.0, 20.0])?;
    let mill = cylinder(&Frame::at([0.0, 0.0, 5.0]), 5.0, 30.0)?;
    let plate = plate.cut_swept(&mill, &pocket.motion())?;
    let borer = cylinder(&Frame::at([60.0, 55.0, 5.0]), 3.0, 30.0)?;
    let plate = plate.cut_swept(&borer, &bore.line_to([60.0, 55.0, 5.0]).motion())?;
    let drill = cutter(&Frame::at([8.0, 8.0, 5.0]), Cutter::Drill { point_angle: deg(90.0) }, 4.0, 30.0)?;
    let s = plate.cut_swept(&drill, &holes.motion())?;
    // the island: radius 15 about (60, 55) (the mill of radius 5 turned at 20), its top the plate's, z = 0
    let island_top = s.face_at([70.0, 55.0, 0.0])?;
    assert!(!s.history().origins(island_top).is_empty(), "the island's top has no origin");
    // the drill is swept: its faces end at the holes (its tip at each hole's bottom)
    let found = origins_lie_on_their_faces(&s, &[Placed::InPlace(&plate), Placed::Moved(&drill)])?;
    assert!(found.is_empty(), "cut_swept:\n{}", found.join("\n"));
    Ok(())
}
