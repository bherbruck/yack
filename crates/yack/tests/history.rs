// yack: M4.11 step 1: every op's `History`, checked against audit invariant 3 (PLAN §6.2), warning only until enforced.
use yack::prelude::*;
use yack::{Change, FaceOrigin};

/// Invariant 3's findings for `result`, made from `inputs`: (a) every face has a row with an
/// origin, (b) each origin names a face of its operand, (c) the change agrees with the origins,
/// (d) every operand face is deleted or an origin, never both.
fn audit(op: &str, inputs: &[&Solid], result: &Solid) -> Vec<String> {
    let h = result.history();
    let mut out = Vec::new();
    if usize::from(h.operands()) != inputs.len() {
        out.push(format!("{op}: {} operands recorded, {} taken", h.operands(), inputs.len()));
    }
    let mut used = Vec::new();
    for f in result.faces() {
        let (Some(change), origins) = (h.change(f), h.origins(f)) else {
            out.push(format!("{op}: {f} has no row"));
            continue;
        };
        if origins.is_empty() {
            out.push(format!("{op}: {f} ({change:?}) has no origin"));
        }
        let mut operand_faces = 0;
        for o in origins {
            if let FaceOrigin::Operand { operand, face } | FaceOrigin::Offset { operand, face } = o {
                match inputs.get(usize::from(*operand)) {
                    Some(s) if s.faces().contains(face) => used.push(*face),
                    _ => out.push(format!("{op}: {f} names {face} of operand {operand}, which has no such face")),
                }
                operand_faces += usize::from(matches!(o, FaceOrigin::Operand { .. }));
            }
        }
        let agrees = match change {
            Change::Generated => operand_faces == 0,
            Change::Kept | Change::Modified | Change::Split => operand_faces == 1,
            Change::Merged => origins.len() >= 2,
        };
        if !agrees {
            out.push(format!("{op}: {f} is {change:?} with {operand_faces} operand faces"));
        }
    }
    for s in inputs {
        for f in s.faces() {
            let (gone, kept) = (h.deleted().contains(&f), used.contains(&f));
            if gone == kept {
                out.push(format!("{op}: operand {f} is {}", if gone { "both deleted and an origin" } else { "neither deleted nor an origin" }));
            }
        }
    }
    out
}

/// Every op of step 1's reach, once: (name, inputs, result).
fn calls() -> Result<Vec<(&'static str, Vec<Solid>, Solid)>> {
    let plate = block(&Frame::WORLD, [10.0, 10.0, 4.0])?;
    let pin = cylinder(&Frame::at([5.0, 5.0, -1.0]), 2.0, 6.0)?;
    let other = block(&Frame::at([5.0, 0.0, 0.0]), [10.0, 10.0, 4.0])?;
    let top = plate.edge_at([5.0, 0.0, 4.0])?;
    let face = plate.face_at([5.0, 5.0, 4.0])?;
    let side = Loop::polygon(&[[0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [0.0, 3.0]])?;
    let profile = Profile::new(side, vec![])?;
    Ok(vec![
        ("block", vec![], plate.clone()),
        ("cylinder", vec![], pin.clone()),
        ("extrude", vec![], extrude(&Frame::WORLD, &profile, 2.0)?),
        ("revolve", vec![], revolve(&Frame::WORLD, &profile, deg(360.0))?),
        ("cutter", vec![], cutter(&Frame::WORLD, Cutter::Ball, 3.0, 20.0)?),
        ("union", vec![plate.clone(), other.clone()], plate.union(&other)?),
        ("intersection", vec![plate.clone(), other.clone()], plate.intersection(&other)?),
        ("difference", vec![plate.clone(), pin.clone()], plate.difference(&pin)?),
        ("difference_all", vec![plate.clone(), pin.clone()], plate.difference_all(core::slice::from_ref(&pin))?),
        ("fillet", vec![plate.clone()], plate.fillet(&[top], 1.0)?),
        ("chamfer", vec![plate.clone()], plate.chamfer(&[top], 1.0)?),
        ("shell", vec![plate.clone()], plate.shell(&[face], 1.0)?),
        ("offset", vec![plate.clone()], plate.offset(0.5)?),
        ("transform", vec![plate.clone()], plate.transform(Rigid::translation([1.0, 2.0, 3.0]))?),
        ("named", vec![plate.clone()], plate.named("plate")),
        ("decode", vec![], yack::codec::decode(&yack::codec::encode(&plate)?)?),
    ])
}

/// Step 1: the findings are printed per op, not yet failed on (PLAN §6.2: invariant 3 warns
/// until History is enforced); the ops the names fully cover are held to it now.
#[test]
fn every_op_has_a_history_and_its_findings_are_reported() -> Result<()> {
    let mut total = 0;
    for (op, inputs, result) in calls()? {
        let refs: Vec<&Solid> = inputs.iter().collect();
        let found = audit(op, &refs, &result);
        for f in &found {
            eprintln!("invariant 3 (warning, {}): {f}", result.strategy());
        }
        {
            assert!(found.is_empty(), "{op}: {found:?}");
        }
        total += found.len();
    }
    eprintln!("invariant 3: {total} findings over every op");
    Ok(())
}

#[test]
fn a_drilled_plate_says_where_each_face_came_from() -> Result<()> {
    let plate = block(&Frame::WORLD, [10.0, 10.0, 4.0])?;
    let pin = cylinder(&Frame::at([5.0, 5.0, -1.0]), 2.0, 6.0)?;
    let drilled = plate.difference(&pin)?;
    let h = drilled.history();
    let wall = drilled.face_at([7.0, 5.0, 2.0])?;
    assert_eq!(h.change(wall), Some(Change::Modified));
    assert!(matches!(h.origins(wall), [FaceOrigin::Operand { operand: 1, .. }]));
    // the pin's two caps are gone, its side became the hole's wall; the plate's four sides are kept
    assert_eq!(h.deleted().len(), 2);
    let kept = h.rows().filter(|(_, c, _)| *c == Change::Kept).count();
    assert_eq!(kept, 4);
    Ok(())
}

#[test]
fn three_hundred_tools_cut_in_one_operation_still_give_a_history() -> Result<()> {
    let plate = block(&Frame::WORLD, [10.0, 10.0, 1.0])?;
    // 300 tools, all clear of the plate: the plate comes back whole, its history says nothing it cannot number
    let tools: Vec<Solid> = (0..300).map(|i| block(&Frame::at([20.0 + 2.0 * f64::from(i), 0.0, 0.0]), [1.0, 1.0, 1.0])).collect::<Result<_>>()?;
    let cut = plate.difference_all(&tools)?;
    assert!((cut.volume() - 100.0).abs() < 1e-9);
    let h = cut.history();
    assert_eq!(h.rows().count(), cut.faces().len());
    Ok(())
}

#[test]
fn a_decoded_solid_takes_part_in_an_operation_with_a_history() -> Result<()> {
    let plate = block(&Frame::WORLD, [10.0, 10.0, 2.0])?;
    let decoded = yack::codec::decode(&yack::codec::encode(&plate)?)?;
    let drilled = decoded.difference(&cylinder(&Frame::at([5.0, 5.0, -1.0]), 2.0, 4.0)?)?;
    assert_eq!(drilled.history().rows().count(), drilled.faces().len());
    Ok(())
}

#[test]
fn a_round_comes_from_the_edge_it_rounds_and_a_corner_from_the_vertex() -> Result<()> {
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let edges = [b.edge_at([5.0, 0.0, 10.0])?, b.edge_at([0.0, 5.0, 10.0])?, b.edge_at([0.0, 0.0, 5.0])?];
    let r = b.fillet(&edges, 1.0)?;
    let h = r.history();
    for (k, e) in edges.iter().enumerate() {
        let from: Vec<FaceId> = h.rows().filter(|(_, _, o)| o.contains(&FaceOrigin::Edge { operand: 0, edge: *e })).map(|(f, _, _)| f).collect();
        assert_eq!(from.len(), 1, "edge {k}");
    }
    let corner = b.vertices().into_iter().find(|&v| b.vertex(v).is_ok_and(|x| x.point().to_array() == [0.0, 0.0, 10.0]));
    let at_corner = h.rows().filter(|(_, _, o)| o.iter().any(|x| matches!(x, FaceOrigin::Vertex { vertex, .. } if Some(*vertex) == corner))).count();
    assert_eq!(at_corner, 1);
    Ok(())
}

#[test]
fn a_step_file_read_back_numbers_its_faces() -> Result<()> {
    let b = block(&Frame::WORLD, [1.0, 2.0, 3.0])?;
    let read = yack::step::read(&yack::step::write(&b)?)?;
    let h = read.history();
    let n: Vec<u32> = h.rows().filter_map(|(_, _, o)| match o { [FaceOrigin::Read { face }] => Some(*face), _ => None }).collect();
    assert_eq!(n, (0..6).collect::<Vec<u32>>());
    Ok(())
}

/// A seeded xorshift: the same chains every run.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: usize) -> usize {
        usize::try_from(self.next() % u64::try_from(n).unwrap_or(1)).unwrap_or(0)
    }
    fn unit(&mut self) -> f64 {
        f64::from(u32::try_from(self.next() >> 40).unwrap_or(0)) / f64::from(1u32 << 24)
    }
}

/// One step of a chain on `s`: a blend, a boolean with a fresh tool, or a move; `None` when the
/// step does not apply (the chain then tries another).
fn step(r: &mut Rng, s: &Solid) -> Option<(&'static str, Solid, Option<Solid>)> {
    let edges = s.edges();
    match r.below(5) {
        0 => s.fillet(&[*edges.get(r.below(edges.len()))?], 0.3).ok().map(|x| ("fillet", x, None)),
        1 => s.chamfer(&[*edges.get(r.below(edges.len()))?], 0.3).ok().map(|x| ("chamfer", x, None)),
        2 => {
            let tool = block(&Frame::at([2.0 + 6.0 * r.unit(), 2.0 + 6.0 * r.unit(), 2.0 + 4.0 * r.unit()]), [3.0, 3.0, 3.0]).ok()?;
            s.union(&tool).ok().map(|x| ("union", x, Some(tool)))
        }
        3 => {
            let tool = cylinder(&Frame::at([2.0 + 6.0 * r.unit(), 2.0 + 6.0 * r.unit(), -1.0]), 0.5 + r.unit(), 12.0).ok()?;
            s.difference(&tool).ok().map(|x| ("difference", x, Some(tool)))
        }
        _ => s.transform(Rigid::translation([r.unit(), r.unit(), 0.0])).ok().map(|x| ("transform", x, None)),
    }
}

/// M4.11's property: over seeded 5-op chains, every step's history passes invariant 3, the composed history names only faces of the chain's own inputs, and
/// composing is associative.
#[test]
fn composed_histories_over_five_op_chains_reach_back_to_the_inputs() -> Result<()> {
    for seed in 1..=40u64 {
        let mut r = Rng(0x9E37_79B9_7F4A_7C15 ^ seed);
        let start = block(&Frame::WORLD, [10.0, 10.0, 8.0])?;
        let mut inputs: Vec<FaceId> = start.faces();
        let mut s = start;
        let mut hs = Vec::new();
        let mut tries = 0;
        while hs.len() < 5 && tries < 40 {
            tries += 1;
            let Some((op, next, tool)) = step(&mut r, &s) else { continue };
            let mut ops = vec![&s];
            ops.extend(tool.as_ref());
            let found = audit(op, &ops, &next);
            assert!(found.is_empty(), "seed {seed} ({}): {found:?}", next.strategy());
            if let Some(t) = &tool {
                inputs.extend(t.faces());
            }
            hs.push(next.history().clone());
            s = next;
        }
        assert_eq!(hs.len(), 5, "seed {seed}: the chain stalled");
        let whole = hs.iter().skip(1).fold(hs.first().cloned().unwrap_or_default(), |earlier, later| later.compose(0, &earlier));
        for (f, _, origins) in whole.rows() {
            for o in origins {
                if let FaceOrigin::Operand { face, .. } | FaceOrigin::Offset { face, .. } = o {
                    assert!(inputs.contains(face), "seed {seed}: {f} comes from {face}, not a face of the chain's inputs");
                }
            }
        }
        for w in hs.windows(3) {
            let [a, b, c] = w else { continue };
            let (left, right) = (c.compose(0, &b.compose(0, a)), c.compose(0, b).compose(0, a));
            for ((f, x, o), (_, y, p)) in left.rows().zip(right.rows()) {
                assert_eq!((x, o), (y, p), "seed {seed}: {f} composes differently");
            }
            assert_eq!(left.deleted(), right.deleted(), "seed {seed}: deleted faces compose differently");
            assert_eq!(left, right, "seed {seed}: compose is not associative");
        }
    }
    Ok(())
}

#[test]
fn an_extrusion_below_its_plane_is_made_from_nothing_like_one_above() -> Result<()> {
    let rect = Profile::new(Loop::polygon(&[[0.0, 0.0], [3.0, 0.0], [3.0, 2.0], [0.0, 2.0]])?, vec![])?;
    let down = extrude(&Frame::WORLD, &rect, -4.0)?;
    let h = down.history();
    assert_eq!(h.operands(), 0);
    assert!(audit("extrude down", &[], &down).is_empty());
    assert!(h.rows().all(|(_, c, o)| c == Change::Generated && matches!(o, [FaceOrigin::Segment { .. }])));
    Ok(())
}


/// The cadrs-only ops' histories, reported (not yet held to invariant 3): how many faces each
/// answer has, how many have an origin, and the audit's findings. `--nocapture` prints the table.
#[test]
fn cadrs_only_ops_report_their_histories() -> Result<()> {
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let top = b.face_at([5.0, 5.0, 10.0])?;
    let sq = Profile::rectangle([-5.0, -5.0], [5.0, 5.0])?;
    let small = Profile::rectangle([-1.0, -1.0], [1.0, 1.0])?;
    let rim = Profile::circle([0.0, 0.0], 5.0)?;
    let up = |x: f64, y: f64, z: [f64; 3]| Spline3::bezier(&[[x, y, 0.0], z]);
    let posts = [[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]];
    let guides = posts.map(|[x, y]| up(x, y, [x, y, 4.0])).into_iter().collect::<Result<Vec<_>>>()?;
    let spires = posts.map(|[x, y]| up(x, y, [0.0, 0.0, 3.0])).into_iter().collect::<Result<Vec<_>>>()?;
    let tri = |a: [f64; 3], c: [f64; 3], d: [f64; 3]| -> Result<Patch> {
        Ok(Patch::PlanarFill { boundary: vec![Spline3::bezier(&[a, c])?, Spline3::bezier(&[c, d])?, Spline3::bezier(&[d, a])?] })
    };
    let (o, x, y, z) = ([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let corners = [Point3::new(0.0, 0.0, 0.0), Point3::new(40.0, 0.0, 0.0), Point3::new(20.0, 34.0, 0.0)];
    let net = vec![vec![[0.0, 0.0, 12.0].into(), [0.0, 10.0, 12.0].into()], vec![[10.0, 0.0, 12.0].into(), [10.0, 10.0, 12.0].into()]];
    let mill = cylinder(&Frame::at([2.0, 5.0, 9.0]), 1.0, 3.0)?;
    let ball = sphere(&Frame::WORLD, 1.0)?;
    // the rational quadratic NURBS sphere of radius 5 (nurbs_solid's own example)
    let ring = [[1., 0.], [1., 1.], [0., 1.], [-1., 1.], [-1., 0.], [-1., -1.], [0., -1.], [1., -1.], [1., 0.]];
    let arc = [[0., -5.], [5., -5.], [5., 0.], [5., 5.], [0., 5.]];
    let sphere_net: Vec<Vec<Point3>> = ring.iter().map(|&[x, y]| arc.iter().map(|&[r, z]| Point3::new(r * x, r * y, z)).collect()).collect();
    let wt = [1.0, std::f64::consts::FRAC_1_SQRT_2, 0.5];
    let w: Vec<Vec<f64>> = (0..9usize).map(|i| (0..5usize).map(|j| wt[i % 2 + j % 2]).collect()).collect();
    let (ku, kv) = ([0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.], [0., 0., 0., 0.5, 0.5, 1., 1., 1.]);
    let calls: Vec<(&str, Vec<&Solid>, Result<Solid>)> = vec![
        ("chamfer_angle", vec![&b], b.chamfer_angle(b.edge_at([5.0, 0.0, 10.0])?, top, 1.0, deg(45.0))),
        ("cut_swept", vec![&b, &mill], b.cut_swept(&mill, &Motion::slide([6.0, 0.0, 0.0]))),
        ("spindle_torus", vec![], spindle_torus(&Frame::WORLD, 1.0, 2.0)),
        ("screw_tapered", vec![], screw_tapered(&Frame::WORLD, &Profile::rectangle([4.0, 0.0], [5.0, 1.0])?, Lead::per_turn(3.0), deg(360.0), 0.1)),
        ("sweep_mitered", vec![], sweep_mitered(&Frame::along(corners[0], Dir3::X)?, &sq, &corners, false)),
        ("sewn", vec![], sewn(&[tri(o, y, x)?, tri(o, x, z)?, tri(o, z, y)?, tri(x, y, z)?])),
        ("loft_guided", vec![], loft_guided(&[(Frame::WORLD, small.clone()), (Frame::at([0.0, 0.0, 4.0]), small.clone())], &guides)),
        ("extrude_drafted", vec![], extrude_drafted(&Frame::WORLD, &sq, 10.0, deg(5.0), false)),
        ("ruled", vec![], ruled(&Frame::at([0.0, 0.0, -5.0]), &rim, &Frame::new([0.0, 0.0, 5.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0])?, &rim)),
        ("sweep_helix", vec![], sweep_helix(&Frame::along([10.0, 0.0, 0.0], [0.0, 62.83, 5.0])?, &Profile::circle([0.0, 0.0], 1.0)?, [0.0; 3], Dir3::Z, Lead::per_turn(5.0), deg(360.0))),
        ("sweep_scaled", vec![], sweep_scaled(&Frame::WORLD, &small, &[PathPiece::Line { length: 10.0 }], deg(0.0), 0.5)),
        ("loft_to_point", vec![], loft_to_point(&Frame::WORLD, &small, [0.0, 0.0, 3.0], &spires)),
        ("replace_face", vec![&b], b.replace_face(top, &Patch::Bezier { ctrl: net })),
        ("thicken", vec![&b], b.thicken(&[top], 1.0, Join::Round)),
        ("shell_rounded", vec![&b], b.shell_rounded(&[top], 1.0)),
        ("shell_outward_rounded", vec![&b], b.shell_outward_rounded(&[top], 1.0)),
        ("swept", vec![&ball], ball.swept(&Motion::slide([5.0, 0.0, 0.0]))),
        ("nurbs_solid", vec![], nurbs_solid(&Frame::WORLD, [2, 2], [&ku, &kv], &sphere_net, Some(&w))),
    ];
    for (op, inputs, made) in calls {
        match made {
            Ok(s) => {
                let h = s.history();
                let with = h.rows().filter(|(_, _, o)| !o.is_empty()).count();
                let mut kinds: Vec<String> = h.rows().flat_map(|(_, _, o)| o.iter().map(|x| format!("{x:?}").split([' ', '{', '(']).next().unwrap_or("").to_string())).collect();
                kinds.sort();
                kinds.dedup();
                let found = audit(op, &inputs, &s);
                eprintln!("cadrs-only {op} ({}): {} faces, {with} with an origin {kinds:?}; {} findings", s.strategy(), s.faces().len(), found.len());
            }
            Err(e) => eprintln!("cadrs-only {op}: refused ({:?})", e.kind),
        }
    }
    Ok(())
}


/// The native rungs (M4) under `bakeoff::force(Native)`: each answer they give is held to
/// invariant 3, which they meet by naming their faces from the start (the M4 acceptance rule).
#[cfg(feature = "bakeoff")]
#[test]
fn native_rungs_name_their_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, force};
    let b = block(&Frame::WORLD, [10.0, 10.0, 4.0])?;
    let pin = cylinder(&Frame::WORLD, 2.0, 6.0)?;
    let ball = sphere(&Frame::WORLD, 1.0)?;
    let inputs = [("block", &b), ("cylinder", &pin), ("sphere", &ball)];
    let (rim, cap) = (pin.edge_at([2.0, 0.0, 6.0])?, pin.face_at([0.0, 0.0, 6.0])?);
    force(Engine::Native);
    let mut swept: Vec<(&str, &Solid, Result<Solid>)> = inputs.iter().map(|&(n, s)| (n, s, s.swept(&Motion::slide([5.0, 2.0, 1.0])))).collect();
    // yack-blend's native chamfer_angle: a rim between coaxial faces of revolution (a cylinder's top)
    swept.push(("cylinder's rim, chamfered", &pin, pin.chamfer_angle(rim, cap, 0.5, deg(45.0))));
    force(Engine::Both);
    let mut built = 0;
    for (name, input, made) in swept {
        match made {
            Ok(s) => {
                let found = audit("native", &[input], &s);
                assert!(found.is_empty(), "native, {name}: {found:?}");
                eprintln!("native, {name}: {} faces, every one with an origin", s.faces().len());
                if name.ends_with("chamfered") {
                    // the bevel (`bevel_0`) comes from the very edge chamfered
                    let from_rim = s.history().rows().filter(|(_, _, o)| o.contains(&FaceOrigin::Edge { operand: 0, edge: rim })).count();
                    assert_eq!(from_rim, 1, "native chamfer_angle: the bevel should come from the rim edge");
                }
                built += 1;
            }
            Err(e) => eprintln!("native, {name}: declined ({:?}: {})", e.kind, e.detail),
        }
    }
    assert!(built > 0, "the native rungs built none of the cases");
    Ok(())
}


/// `force_op` narrows the forced engine to one op: the operands come from the default ladder (a
/// block, which no native rung builds, still builds), and only `swept` is held to the native rung.
#[cfg(feature = "bakeoff")]
#[test]
fn forcing_one_op_leaves_the_others_on_their_ladders() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    force(Engine::Native);
    let refused = block(&Frame::WORLD, [2.0, 2.0, 2.0]).is_err();
    force_op("swept", Engine::Native);
    let b = block(&Frame::WORLD, [2.0, 2.0, 2.0]);
    let slid = b.as_ref().ok().map(|b| b.swept(&Motion::slide([3.0, 0.0, 0.0])));
    force(Engine::Both);
    assert!(refused, "force(Native) holds every op to its native rungs, so a block is refused");
    let s = slid.ok_or_else(|| yack::Error::invalid("test", "block", "built on its own ladder"))??;
    assert_eq!(built_by(&s), "native");
    Ok(())
}


/// yack-build's native `ruled` under `force_op("ruled", Native)`: a hyperboloid's caps and side
/// all trace to their profile segments (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_ruled_rung_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let rim = Profile::circle([0.0, 0.0], 5.0)?;
    let top = Frame::new([0.0, 0.0, 5.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0])?;
    force_op("ruled", Engine::Native);
    let made = ruled(&Frame::at([0.0, 0.0, -5.0]), &rim, &top, &rim);
    force(Engine::Both);
    let h = made?;
    assert_eq!(built_by(&h), "native");
    let found = audit("native ruled", &[], &h);
    assert!(found.is_empty(), "native ruled: {found:?}");
    eprintln!("native ruled: {} faces, every one with an origin", h.faces().len());
    Ok(())
}


/// yack-build's native `extrude_drafted` under `force_op`: a drafted square's caps and four sides
/// all trace to the profile (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_drafted_extrusion_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let sq = Profile::rectangle([-5.0, -5.0], [5.0, 5.0])?;
    force_op("extrude_drafted", Engine::Native);
    let made = extrude_drafted(&Frame::WORLD, &sq, 10.0, deg(5.0), false);
    force(Engine::Both);
    let f = made?;
    assert_eq!(built_by(&f), "native");
    let found = audit("native extrude_drafted", &[], &f);
    assert!(found.is_empty(), "native extrude_drafted: {found:?}");
    eprintln!("native extrude_drafted: {} faces, every one with an origin", f.faces().len());
    Ok(())
}


/// yack-build's native `spindle_torus` under `force_op`: the apple's one face traces to its tube
/// (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_spindle_torus_names_its_face_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    force_op("spindle_torus", Engine::Native);
    let made = spindle_torus(&Frame::WORLD, 1.0, 2.0);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    let found = audit("native spindle_torus", &[], &s);
    assert!(found.is_empty(), "native spindle_torus: {found:?}");
    eprintln!("native spindle_torus: {} faces, every one with an origin", s.faces().len());
    Ok(())
}


/// yack-edit's rounded-shell rungs under `force_op(op, Springrep)`: what they build is held to
/// invariant 3 (they decline outside their cases; at least one of these builds).
#[cfg(feature = "bakeoff")]
#[test]
fn the_rounded_shell_rungs_name_their_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let top = b.face_at([5.0, 5.0, 10.0])?;
    let mut built = 0;
    for op in ["shell_rounded", "shell_outward_rounded"] {
        force_op(op, Engine::Springrep);
        let made = if op == "shell_rounded" { b.shell_rounded(&[top], 1.0) } else { b.shell_outward_rounded(&[top], 1.0) };
        force(Engine::Both);
        match made {
            Ok(s) => {
                assert_eq!(built_by(&s), "springrep", "{op}");
                let found = audit(op, &[&b], &s);
                assert!(found.is_empty(), "{op}: {found:?}");
                eprintln!("{op}: {} faces, every one with an origin", s.faces().len());
                built += 1;
            }
            Err(e) => eprintln!("{op}: declined ({:?}: {})", e.kind, e.detail),
        }
    }
    assert!(built > 0, "neither rounded-shell rung built the open box");
    Ok(())
}


/// spindle_torus runs yack-build's rung first, and it builds a horn torus too (tube radius equal
/// to the ring's, since w-h2-87): two torus faces meeting at the centre, every face with a History
/// origin, V = 2π²Rr² = 250π² and A = 4π²Rr = 100π² (R = r = 5).
#[cfg(feature = "bakeoff")]
#[test]
fn a_horn_torus_is_built_natively() -> Result<()> {
    use std::f64::consts::PI;
    use yack::bakeoff::built_by;
    let spindle = spindle_torus(&Frame::WORLD, 3.0, 5.0)?;
    assert_eq!(built_by(&spindle), "native");
    let horn = spindle_torus(&Frame::WORLD, 5.0, 5.0)?;
    assert_eq!(built_by(&horn), "native");
    assert!(horn.check().is_empty());
    assert_eq!(horn.faces().len(), 2);
    let found = audit("spindle_torus", &[], &horn);
    assert!(found.is_empty(), "spindle_torus: {found:?}");
    let (v, a) = (250.0 * PI * PI, 100.0 * PI * PI);
    assert!((horn.volume() - v).abs() <= 1e-9 * v, "volume {} against {v}", horn.volume());
    assert!((horn.area() - a).abs() <= 1e-9 * a, "area {} against {a}", horn.area());
    Ok(())
}


/// delete_faces runs springrep first: a drilled block's hole deleted on that rung, every face with a
/// History origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_delete_faces_rung_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let drilled = b.difference(&cylinder(&Frame::at([5.0, 5.0, -1.0]), 2.0, 12.0)?)?;
    let wall = drilled.face_at([3.0, 5.0, 5.0])?;
    force_op("delete_faces", Engine::Springrep);
    let made = drilled.delete_faces(&[wall]);
    force(Engine::Both);
    let filled = made?;
    assert_eq!(built_by(&filled), "springrep");
    let found = audit("delete_faces", &[&drilled], &filled);
    assert!(found.is_empty(), "delete_faces: {found:?}");
    Ok(())
}


/// thicken with sharp joins runs springrep's mitre first: the two sharp bench inputs (an open box
/// grown out, an angle bracket) on the native path, every face with a History origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_sharp_thicken_rung_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let c = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let tray = c.faces_at(&[[5.0, 5.0, 0.0], [0.0, 5.0, 5.0], [10.0, 5.0, 5.0], [5.0, 0.0, 5.0], [5.0, 10.0, 5.0]])?;
    let b = block(&Frame::WORLD, [10.0, 8.0, 10.0])?;
    let legs = b.faces_at(&[[5.0, 4.0, 0.0], [0.0, 4.0, 5.0]])?;
    force_op("thicken", Engine::Springrep);
    let made = [(&c, c.thicken(&tray, 1.0, Join::Sharp)), (&b, b.thicken(&legs, 1.0, Join::Sharp))];
    force(Engine::Both);
    for (input, out) in made {
        let s = out?;
        assert_eq!(built_by(&s), "springrep");
        let found = audit("thicken sharp", &[input], &s);
        assert!(found.is_empty(), "thicken sharp: {found:?}");
        eprintln!("thicken sharp: {} faces, every one with an origin", s.faces().len());
    }
    Ok(())
}


/// shell runs springrep first: an open box and an open cylinder shelled on that rung, every face
/// with a History origin (invariant 3); a sphere open at a cap, which springrep declined until
/// w-h5-95 (special cavities), is answered by it too, every face named.
#[cfg(feature = "bakeoff")]
#[test]
fn the_shell_rungs_name_their_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let b = block(&Frame::WORLD, [10.0, 8.0, 6.0])?;
    let lid = b.face_at([5.0, 4.0, 6.0])?;
    let c = cylinder(&Frame::WORLD, 5.0, 10.0)?;
    let cap = c.face_at([1.0, 1.0, 10.0])?;
    force_op("shell", Engine::Springrep);
    let inward = [(&b, b.shell(&[lid], 1.0)), (&c, c.shell(&[cap], 1.0))];
    force(Engine::Both);
    for (input, out) in inward {
        let s = out?;
        assert_eq!(built_by(&s), "springrep");
        let found = audit("shell", &[input], &s);
        assert!(found.is_empty(), "shell: {found:?}");
        eprintln!("shell: {} faces, every one with an origin", s.faces().len());
    }
    let cut = sphere(&Frame::WORLD, 5.0)?.split(&Plane::new([0.0, 0.0, 3.0], [0.0, 0.0, -1.0])?)?.front;
    let domed = cut.shell(&[cut.face_at([1.0, 1.0, 3.0])?], 1.0)?;
    assert_eq!(built_by(&domed), "springrep");
    assert!(domed.check().is_empty() && domed.volume() > 0.0);
    let found = audit("shell", &[&cut], &domed);
    assert!(found.is_empty(), "shell: {found:?}");
    Ok(())
}


/// springrep's shell rung names every face of shelled frustums (open at both ends, sealed below the
/// opening, tall), a shelled rounded box and an open box shelled outward (invariant 3): the inputs
/// of the bench cases it once left faces unnamed on.
#[cfg(feature = "bakeoff")]
#[test]
fn the_shell_rung_names_every_face_of_frustums_and_rounded_boxes() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let f = cone(&Frame::WORLD, 6.0, 3.0, 4.0)?;
    let (bottom, top) = (f.face_at([1.0, 1.0, 0.0])?, f.face_at([1.0, 1.0, 4.0])?);
    let tall = cone(&Frame::WORLD, 7.0, 1.0, 8.0)?;
    let tall_top = tall.face_at([0.2, 0.2, 8.0])?;
    let b = block(&Frame::WORLD, [20.0, 14.0, 10.0])?;
    let corners = [[0.0, 0.0, 5.0], [20.0, 0.0, 5.0], [20.0, 14.0, 5.0], [0.0, 14.0, 5.0]];
    let r = b.fillet(&corners.iter().map(|&p| b.edge_at(p)).collect::<Result<Vec<_>>>()?, 2.0)?;
    let r_top = r.face_at([10.0, 7.0, 10.0])?;
    force_op("shell", Engine::Springrep);
    let made = [
        (&f, f.shell(&[bottom, top], 2.7)),
        (&f, f.shell(&[top], 2.7)),
        (&tall, tall.shell(&[tall_top], 2.0)),
        (&r, r.shell(&[r_top], 2.0)),
    ];
    let c = block(&Frame::WORLD, [10.0, 8.0, 6.0])?;
    force_op("shell_outward", Engine::Springrep);
    let outward = c.shell_outward(&[c.face_at([5.0, 4.0, 6.0])?], 1.0);
    force(Engine::Both);
    let made = made.into_iter().chain([(&c, outward)]);
    for (input, out) in made {
        let s = out?;
        assert_eq!(built_by(&s), "springrep");
        let found = audit("shell", &[input], &s);
        assert!(found.is_empty(), "shell: {found:?}");
    }
    Ok(())
}


/// thicken with round joins: yack-edit's thicken_sheet rung (after cadrs, as "native") under
/// `force_op`: an angle bracket's two legs grown out and joined round, every face with a History
/// origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_round_thicken_rung_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let b = block(&Frame::WORLD, [10.0, 8.0, 10.0])?;
    let legs = b.faces_at(&[[5.0, 4.0, 0.0], [0.0, 4.0, 5.0]])?;
    force_op("thicken", Engine::Native);
    let made = b.thicken(&legs, 1.0, Join::Round);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    let found = audit("thicken round", &[&b], &s);
    assert!(found.is_empty(), "thicken round: {found:?}");
    eprintln!("thicken round: {} faces, every one with an origin", s.faces().len());
    Ok(())
}


/// fillet_variable runs yack-edit's exact round first: a cube edge rounded from 1 to 2 under
/// `force_op(.., Native)`, every face with a History origin (invariant 3); a cylinder's rim, not
/// straight, which that rung declines, is answered by cadrs.
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_variable_round_names_its_faces_and_falls_through_to_cadrs() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let cube = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let edge = cube.edge_at([10.0, 10.0, 5.0])?;
    force_op("fillet_variable", Engine::Native);
    let made = cube.fillet_variable(edge, [10.0, 10.0, 0.0], 1.0, 2.0);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    let found = audit("fillet_variable", &[&cube], &s);
    assert!(found.is_empty(), "fillet_variable: {found:?}");
    assert_eq!(built_by(&cube.fillet_variable(edge, [10.0, 10.0, 0.0], 1.0, 2.0)?), "native");
    let c = cylinder(&Frame::WORLD, 5.0, 10.0)?;
    let rim = c.edge_at([5.0, 0.0, 10.0])?;
    let r = c.fillet_variable(rim, [5.0, 0.0, 10.0], 1.0, 2.0)?;
    assert_eq!(built_by(&r), "cadrs");
    assert!(r.check().is_empty() && r.volume() > 0.0);
    Ok(())
}


/// chamfer_two's native turned-rim rung (after springrep, before cadrs): a hemisphere's rim and a
/// lens's rim bevelled by two setbacks under `force_op(.., Native)`, every face with a History origin
/// (invariant 3), and the default ladder reaching that rung where springrep declines.
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_turned_rim_chamfer_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let hemi = sphere(&Frame::WORLD, 5.0)?.split(&Plane::new([0.0, 0.0, 0.0], [0.0, 0.0, 1.0])?)?.front;
    let (rim, flat) = (hemi.edge_at([0.0, 5.0, 0.0])?, hemi.face_at([1.0, 1.0, 0.0])?);
    let lens = sphere(&Frame::at([0.0, 0.0, 3.0]), 5.0)?.intersection(&sphere(&Frame::at([0.0, 0.0, -3.0]), 5.0)?)?;
    let (seam, cap) = (lens.edge_at([0.0, 4.0, 0.0])?, lens.face_at([0.0, 3.0, 1.0])?);
    force_op("chamfer_two", Engine::Native);
    let made = [(&hemi, hemi.chamfer_two(rim, flat, 2.0, 1.0)), (&lens, lens.chamfer_two(seam, cap, 2.0, 1.0))];
    force(Engine::Both);
    for (input, out) in made {
        let s = out?;
        assert_eq!(built_by(&s), "native");
        let found = audit("chamfer_two", &[input], &s);
        assert!(found.is_empty(), "chamfer_two: {found:?}");
        eprintln!("chamfer_two: {} faces, every one with an origin", s.faces().len());
    }
    assert_eq!(built_by(&hemi.chamfer_two(rim, flat, 2.0, 1.0)?), "native");
    Ok(())
}


/// nurbs_solid's native rung (yack-build's closed net, after cadrs) under `force_op`: the rational
/// quadratic NURBS sphere of radius 5, its one face `side` with a History origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_nurbs_solid_rung_names_its_face_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let ring = [[1., 0.], [1., 1.], [0., 1.], [-1., 1.], [-1., 0.], [-1., -1.], [0., -1.], [1., -1.], [1., 0.]];
    let arc = [[0., -5.], [5., -5.], [5., 0.], [5., 5.], [0., 5.]];
    let net: Vec<Vec<Point3>> = ring.iter().map(|&[x, y]| arc.iter().map(|&[r, z]| Point3::new(r * x, r * y, z)).collect()).collect();
    let wt = [1.0, std::f64::consts::FRAC_1_SQRT_2, 0.5];
    let w: Vec<Vec<f64>> = (0..9usize).map(|i| (0..5usize).map(|j| wt[i % 2 + j % 2]).collect()).collect();
    let (ku, kv) = ([0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.], [0., 0., 0., 0.5, 0.5, 1., 1., 1.]);
    force_op("nurbs_solid", Engine::Native);
    let made = nurbs_solid(&Frame::WORLD, [2, 2], [&ku, &kv], &net, Some(&w));
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    let found = audit("nurbs_solid", &[], &s);
    assert!(found.is_empty(), "nurbs_solid: {found:?}");
    eprintln!("nurbs_solid: {} faces, every one with an origin", s.faces().len());
    Ok(())
}


/// move_faces runs springrep first: a drilled block's top raised on that rung under `force_op`,
/// every face with a History origin (invariant 3), and the default ladder choosing it.
#[cfg(feature = "bakeoff")]
#[test]
fn the_springrep_move_faces_rung_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let b = block(&Frame::WORLD, [40.0, 30.0, 10.0])?;
    let drilled = b.difference(&cylinder(&Frame::at([20.0, 15.0, -1.0]), 5.0, 12.0)?)?;
    let top = drilled.face_at([5.0, 5.0, 10.0])?;
    let up = Rigid::translation([0.0, 0.0, 6.0]);
    force_op("move_faces", Engine::Springrep);
    let made = drilled.move_faces(&[top], &up);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "springrep");
    let found = audit("move_faces", &[&drilled], &s);
    assert!(found.is_empty(), "move_faces: {found:?}");
    eprintln!("move_faces: {} faces, every one with an origin", s.faces().len());
    assert_eq!(built_by(&drilled.move_faces(&[top], &up)?), "springrep");
    Ok(())
}


/// sewn's native rung (yack-build's sewing, first, before cadrs) under `force_op`: a cube of six flat
/// Bézier patches sewn shut, every face (`patch_<k>`) with a History origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_sewn_rung_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
    let quad = |a: Point3, b: Point3, c: Point3, d: Point3| Patch::Bezier { ctrl: vec![vec![a, b], vec![d, c]] };
    let (o, x, y, z) = (p(0.0, 0.0, 0.0), p(4.0, 0.0, 0.0), p(0.0, 4.0, 0.0), p(0.0, 0.0, 4.0));
    let (xy, xz, yz, xyz) = (p(4.0, 4.0, 0.0), p(4.0, 0.0, 4.0), p(0.0, 4.0, 4.0), p(4.0, 4.0, 4.0));
    let cube = [quad(o, y, xy, x), quad(z, xz, xyz, yz), quad(o, x, xz, z), quad(y, yz, xyz, xy), quad(o, z, yz, y), quad(x, xy, xyz, xz)];
    force_op("sewn", Engine::Native);
    let made = sewn(&cube);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    assert!(s.check().is_empty() && s.volume() > 0.0);
    let found = audit("sewn", &[], &s);
    assert!(found.is_empty(), "sewn: {found:?}");
    eprintln!("sewn: {} faces, every one with an origin, volume {}", s.faces().len(), s.volume());
    assert_eq!(built_by(&sewn(&cube)?), "native");
    Ok(())
}


/// draft runs springrep first: a boss's side drafted on that rung under `force_op`, every face
/// with a History origin (invariant 3); a T block's sides drafted 45° until its bar and stem close,
/// which the faces' moves decline, is built on that rung too, as its bar's and stem's roofs: every
/// face with an origin, and V the integral of its sections, the bar [d, 20 − d] × [d, 4 − d] with the
/// stem [7 + d, 13 − d] × [d, 16 − d] at height d (quadratic in d on [0, 2] and [2, 3], so Simpson's
/// rule on each is exact).
#[cfg(feature = "bakeoff")]
#[test]
fn the_springrep_draft_rung_names_its_faces_and_builds_the_closing_t_block() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let plate = block(&Frame::at([-20.0, -20.0, 0.0]), [40.0, 40.0, 5.0])?;
    let part = plate.union(&cylinder(&Frame::at([0.0, 0.0, 5.0]), 8.0, 12.0)?)?;
    let side = part.face_at([0.0, 8.0, 11.0])?;
    force_op("draft", Engine::Springrep);
    let made = part.draft(&[side], [0.0, 0.0, 5.0], [0.0, 0.0, 1.0], deg(4.0));
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "springrep");
    let found = audit("draft", &[&part], &s);
    assert!(found.is_empty(), "draft: {found:?}");
    let t = [[0.0, 0.0], [20.0, 0.0], [20.0, 4.0], [13.0, 4.0], [13.0, 16.0], [7.0, 16.0], [7.0, 4.0], [0.0, 4.0]];
    let tee = extrude(&Frame::WORLD, &Profile::polygon(&t)?, 8.0)?;
    let sides = tee.faces_where(|f| f.bbox().max.z - f.bbox().min.z > 1.0)?;
    let closed = tee.draft(&sides, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], deg(45.0))?;
    assert_eq!(built_by(&closed), "springrep");
    assert!(closed.check().is_empty());
    let found = audit("draft", &[&tee], &closed);
    assert!(found.is_empty(), "draft: {found:?}");
    let low = |d: f64| (20.0 - 2.0 * d) * (4.0 - 2.0 * d) + (6.0 - 2.0 * d) * (16.0 - 2.0 * d) - (6.0 - 2.0 * d) * (4.0 - 2.0 * d);
    let high = |d: f64| (6.0 - 2.0 * d) * (16.0 - 2.0 * d);
    let simpson = |f: &dyn Fn(f64) -> f64, a: f64, b: f64| (b - a) / 6.0 * (f(a) + 4.0 * f(0.5 * (a + b)) + f(b));
    let v = simpson(&low, 0.0, 2.0) + simpson(&high, 2.0, 3.0);
    assert!((closed.volume() - v).abs() <= 1e-9 * v, "volume {} against {v}", closed.volume());
    Ok(())
}


/// nurbs_solid runs yack-build's rung first, and it builds a NURBS cone too (its apex row pinched
/// to one pole, since w-h2-87): a B-spline side and a plane base, every face with a History
/// origin, V = πr²h/3 = 250π/3 (r = 5, h = 10).
#[cfg(feature = "bakeoff")]
#[test]
fn a_nurbs_cone_is_built_natively() -> Result<()> {
    use yack::bakeoff::built_by;
    let c = [[1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [-1.0, 1.0], [-1.0, 0.0], [-1.0, -1.0], [0.0, -1.0], [1.0, -1.0]];
    let ring: Vec<Vec<Point3>> = c.iter().chain(c.first()).map(|&[x, y]| vec![[5.0 * x, 5.0 * y, 0.0].into(), [0.0, 0.0, 10.0].into()]).collect();
    let ku = [0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0];
    let weights: Vec<Vec<f64>> = (0..9).map(|i| vec![if i % 2 == 0 { 1.0 } else { std::f64::consts::FRAC_1_SQRT_2 }; 2]).collect();
    let cone = nurbs_solid(&Frame::WORLD, [2, 1], [&ku, &[0.0, 0.0, 1.0, 1.0]], &ring, Some(&weights))?;
    assert_eq!(built_by(&cone), "native");
    assert!(cone.check().is_empty());
    assert_eq!(cone.faces().len(), 2);
    let found = audit("nurbs_solid", &[], &cone);
    assert!(found.is_empty(), "nurbs_solid: {found:?}");
    let v = 250.0 * std::f64::consts::PI / 3.0;
    assert!((cone.volume() - v).abs() <= 1e-9 * v, "volume {} against {v}", cone.volume());
    Ok(())
}


/// yack-edit's straight chamfer (native, after springrep, before cadrs) under `force_op`: one cube
/// edge chamfered, and one box rim edge chamfered by two setbacks, every face with a History
/// origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_straight_chamfer_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let cube = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let edge = cube.edge_at([5.0, 0.0, 10.0])?;
    let b = block(&Frame::WORLD, [20.0, 10.0, 6.0])?;
    let (rim, top) = (b.edge_at([10.0, 10.0, 6.0])?, b.face_at([10.0, 5.0, 6.0])?);
    force_op("chamfer", Engine::Native);
    let even = cube.chamfer(&[edge], 2.0);
    force_op("chamfer_two", Engine::Native);
    let uneven = b.chamfer_two(rim, top, 1.0, 2.0);
    force(Engine::Both);
    for (input, out) in [(&cube, even), (&b, uneven)] {
        let s = out?;
        assert_eq!(built_by(&s), "native");
        let found = audit("chamfer", &[input], &s);
        assert!(found.is_empty(), "chamfer: {found:?}");
        eprintln!("straight chamfer: {} faces, every one with an origin", s.faces().len());
    }
    Ok(())
}


/// yack-edit's chamfer of a convex polyhedron's edges (native, after springrep, before cadrs) under
/// `force_op`: every edge of a cube chamfered at once, 26 faces (6 faces, 12 bevels, 8 corner cuts),
/// every one with a History origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_multi_edge_chamfer_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let cube = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    force_op("chamfer", Engine::Native);
    let made = cube.chamfer(&cube.edges(), 2.0);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    assert_eq!(s.faces().len(), 26);
    let found = audit("chamfer", &[&cube], &s);
    assert!(found.is_empty(), "chamfer: {found:?}");
    assert!(s.check().is_empty());
    Ok(())
}


/// yack-edit's round of an inside corner (native, after springrep, before cadrs) under `force_op`:
/// the three concave edges of a notched cube's corner rounded at once, 13 faces, every one with a
/// History origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_inside_corner_round_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let notch = block(&Frame::at([10.0, 10.0, 10.0]), [10.0, 10.0, 10.0])?;
    let s = block(&Frame::WORLD, [20.0, 20.0, 20.0])?.difference(&notch)?;
    let edges = [s.edge_at([15.0, 10.0, 10.0])?, s.edge_at([10.0, 15.0, 10.0])?, s.edge_at([10.0, 10.0, 15.0])?];
    force_op("fillet", Engine::Native);
    let made = s.fillet(&edges, 3.0);
    force(Engine::Both);
    let r = made?;
    assert_eq!(built_by(&r), "native");
    assert_eq!(r.faces().len(), 13);
    let found = audit("fillet", &[&s], &r);
    assert!(found.is_empty(), "fillet: {found:?}");
    assert!(r.check().is_empty());
    Ok(())
}


/// offset_faces runs springrep first: a drilled plate's bore widened on that rung under `force_op`,
/// every face with a History origin (invariant 3); two bores widened until they merge are
/// answered by springrep too since its holes rescue.
#[cfg(feature = "bakeoff")]
#[test]
fn the_springrep_offset_faces_rung_names_its_faces_and_falls_through_to_cadrs() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let plate = block(&Frame::WORLD, [40.0, 30.0, 8.0])?;
    let plate = plate.difference(&cylinder(&Frame::at([20.0, 15.0, -1.0]), 5.0, 10.0)?)?;
    let bore = plate.face_at([20.0, 20.0, 4.0])?;
    force_op("offset_faces", Engine::Springrep);
    let made = plate.offset_faces(&[bore], -2.0);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "springrep");
    let found = audit("offset_faces", &[&plate], &s);
    assert!(found.is_empty(), "offset_faces: {found:?}");
    assert_eq!(built_by(&plate.offset_faces(&[bore], -2.0)?), "springrep");
    let left = cylinder(&Frame::at([15.0, 15.0, -1.0]), 3.0, 10.0)?;
    let right = cylinder(&Frame::at([25.0, 15.0, -1.0]), 3.0, 10.0)?;
    let two = block(&Frame::WORLD, [40.0, 30.0, 8.0])?.difference_all(&[left, right])?;
    let bores = [two.face_at([15.0, 18.0, 4.0])?, two.face_at([25.0, 18.0, 4.0])?];
    // since w-h1's holes rescue (w-h1-156) springrep answers the merged bores too, equal to cadrs:
    // the bench case's value, 7862.467521335166
    let merged = two.offset_faces(&bores, -3.0)?;
    assert_eq!(built_by(&merged), "springrep");
    assert!(merged.check().is_empty() && (merged.volume() - 7862.467521335166).abs() <= 1e-9 * 7862.467521335166);
    Ok(())
}

/// The merged bores' offset on springrep's rung (w-h1's holes rescue): the re-drilled bore walls
/// carry their old walls' names (w-h1-159), so every face has a History origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_springrep_offset_faces_rung_names_merged_bores_for_history() -> Result<()> {
    let left = cylinder(&Frame::at([15.0, 15.0, -1.0]), 3.0, 10.0)?;
    let right = cylinder(&Frame::at([25.0, 15.0, -1.0]), 3.0, 10.0)?;
    let two = block(&Frame::WORLD, [40.0, 30.0, 8.0])?.difference_all(&[left, right])?;
    let bores = [two.face_at([15.0, 18.0, 4.0])?, two.face_at([25.0, 18.0, 4.0])?];
    let merged = two.offset_faces(&bores, -3.0)?;
    let found = audit("offset_faces", &[&two], &merged);
    assert!(found.is_empty(), "offset_faces: {found:?}");
    Ok(())
}


/// swept runs yack-swept's rung first: a tetrahedron screwed one and a half turns along z on that
/// rung under `force_op`, every face with a History origin (invariant 3), and the default ladder
/// choosing it.
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_swept_rung_names_a_screwed_tetrahedron_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let corners = [[-1.0, -1.0, -1.0], [-1.0, 1.0, 1.0], [1.0, -1.0, 1.0], [1.0, 1.0, -1.0]];
    let cube = block(&Frame::at([3.0, -1.0, -1.0]), [2.0, 2.0, 2.0])?;
    let tet = corners.iter().try_fold(cube, |s, &[a, b, c]| s.split(&Plane::new([4.0 + a / 3.0, b / 3.0, c / 3.0], [a, b, c])?).map(|p| p.back))?;
    let screw = Motion::screw(Point3::from([0.0; 3]), Vec3::from([0.0, 0.0, 1.0]), rad(0.0), deg(540.0), Lead::per_turn(5.0));
    force_op("swept", Engine::Native);
    let made = tet.swept(&screw);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    let found = audit("swept", &[&tet], &s);
    assert!(found.is_empty(), "swept: {found:?}");
    eprintln!("swept tetrahedron: {} faces, every one with an origin", s.faces().len());
    assert_eq!(built_by(&tet.swept(&screw)?), "native");
    Ok(())
}


/// yack-swept's legs one after another (native) under `force_op`: a cube slid 5 along x and then
/// 5 along y, 1500 + 1500 − 1000 = 2000, every face with a History origin (invariant 3).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_swept_rung_sweeps_legs_one_after_another() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let cube = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let legs = Motion::then(vec![Motion::slide([5.0, 0.0, 0.0]), Motion::slide([0.0, 5.0, 0.0])]);
    force_op("swept", Engine::Native);
    let made = cube.swept(&legs);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    assert!((s.volume() - 2000.0).abs() < 1e-9 * 2000.0, "volume {}", s.volume());
    let found = audit("swept", &[&cube], &s);
    assert!(found.is_empty(), "swept: {found:?}");
    Ok(())
}


/// w-m11's native rungs behind cadrs, under `force_op(.., Native)`: a block's top replaced by a
/// Bézier net, filled by four parabolas, and a square mitred round an elbow, each with every face
/// given a History origin (invariant 3), or a decline (Unsupported, never Invalid: the facade
/// checks the stated requirements, so a kernel's InvalidInput declines).
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_replace_face_and_mitred_rungs_name_their_faces_or_decline() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let b = block(&Frame::WORLD, [10.0, 10.0, 10.0])?;
    let top = b.face_at([5.0, 5.0, 10.0])?;
    let net = vec![vec![[0.0, 0.0, 12.0].into(), [0.0, 10.0, 12.0].into()], vec![[10.0, 0.0, 12.0].into(), [10.0, 10.0, 12.0].into()]];
    let corners = [[0., 0.], [10., 0.], [10., 10.], [0., 10.], [0., 0.]];
    let mids = [[5., 0., 14.], [10., 5., 6.], [5., 10., 6.], [0., 5., 14.]];
    let arcs = mids.iter().zip(corners.iter().zip(corners.iter().skip(1))).map(|(m, ([a, c], [d, e]))| Spline3::bezier(&[[*a, *c, 10.], *m, [*d, *e, 10.]])).collect::<Result<Vec<_>>>()?;
    let square = Profile::rectangle([-5.0, -5.0], [5.0, 5.0])?;
    let path = [[0.0, 0.0, 0.0], [40.0, 0.0, 0.0], [20.0, 34.64101615137755, 0.0]].map(Point3::from);
    force_op("replace_face", Engine::Native);
    let raised = b.replace_face(top, &Patch::Bezier { ctrl: net });
    let filled = b.replace_face(top, &Patch::Fill { boundary: arcs });
    force_op("sweep_mitered", Engine::Native);
    let elbow = sweep_mitered(&Frame::along([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])?, &square, &path, false);
    force(Engine::Both);
    for (name, input, out) in [("replace_face net", Some(&b), raised), ("replace_face fill", Some(&b), filled), ("sweep_mitered", None, elbow)] {
        match out {
            Ok(s) => {
                assert_eq!(built_by(&s), "native", "{name}");
                let found = audit(name, input.as_slice(), &s);
                assert!(found.is_empty(), "{name}: {found:?}");
                eprintln!("{name}: {} faces, every one with an origin", s.faces().len());
            }
            Err(e) => {
                assert_eq!(e.kind, ErrorKind::Unsupported, "{name}: {e}");
                eprintln!("{name}: declined ({})", e.detail);
            }
        }
    }
    Ok(())
}


/// The drum pushed through a plate (bench swept/drum-pushed-through-plate), for the cut_swept tests.
#[cfg(feature = "bakeoff")]
fn drum_through_plate() -> Result<(Solid, Solid, Motion)> {
    let side = Frame::new([6.0, 0.0, -5.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])?;
    Ok((block(&Frame::at([0.0, -5.0, 0.0]), [20.0, 10.0, 4.0])?, cylinder(&side, 2.0, 8.0)?, Motion::slide([0.0, 0.0, 16.0])))
}

/// cut_swept's native rung holds nothing from cadrs: a drum pushed through a plate, cut under
/// `force_op(.., Native)` by yack-swept's sweep and yack's difference, and with every cadrs rung
/// off (`NoCadrs`) the same cut, of the same volume.
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_cut_swept_rung_holds_nothing_from_cadrs() -> Result<()> {
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let (plate, drum, push) = drum_through_plate()?;
    force_op("cut_swept", Engine::Native);
    let made = plate.cut_swept(&drum, &push);
    force(Engine::NoCadrs);
    let without = plate.cut_swept(&drum, &push);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    assert!(s.check().is_empty());
    assert!((without?.volume() - s.volume()).abs() <= 1e-9 * s.volume());
    Ok(())
}

/// cut_swept's composed native rung names every face: the plate's, the drum's, and the faces the
/// drum's sweep makes (the sweep's feature handed on as the cut's), invariant 3.
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_cut_swept_rung_names_its_faces_for_history() -> Result<()> {
    use yack::bakeoff::{Engine, force, force_op};
    let (plate, drum, push) = drum_through_plate()?;
    force_op("cut_swept", Engine::Native);
    let made = plate.cut_swept(&drum, &push);
    force(Engine::Both);
    let s = made?;
    let found = audit("cut_swept", &[&plate, &drum], &s);
    assert!(found.is_empty(), "cut_swept: {found:?}");
    Ok(())
}


/// The bull-nose groove's tool swept natively (slide 20, a quarter turn about a point 10 off, slide
/// 20) under `force_op`: every face with a History origin (invariant 3), and Pappus's volume
/// `V_mill + A·L`, `L = 40 + 5π` the path of the axis, `A` the mill's axial section.
#[cfg(feature = "bakeoff")]
#[test]
fn the_native_swept_rung_names_a_bull_nose_swept_through_a_corner() -> Result<()> {
    use std::f64::consts::PI;
    use yack::bakeoff::{Engine, built_by, force, force_op};
    let mill = cylinder(&Frame::at([0.0, 0.0, -1.5]), 2.0, 6.5)?;
    let mill = mill.fillet(&[mill.edge_at([0.0, 2.0, -1.5])?], 0.5)?;
    let turn = Motion::turn([20.0, 10.0, 0.0], [0.0, 0.0, 1.0], rad(0.0), deg(90.0));
    let m = Motion::then(vec![Motion::slide([20.0, 0.0, 0.0]), turn, Motion::slide([0.0, 20.0, 0.0])]);
    force_op("swept", Engine::Native);
    let made = mill.swept(&m);
    force(Engine::Both);
    let s = made?;
    assert_eq!(built_by(&s), "native");
    let found = audit("swept", &[&mill], &s);
    assert!(found.is_empty(), "swept: {found:?}");
    let corner = 0.25 * (1.0 - PI / 4.0);
    let d = 0.5 * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
    let v_mill = PI * 4.0 * 6.5 - 2.0 * PI * (2.0 - d) * corner;
    let a = 4.0 * 6.5 - 2.0 * corner;
    let want = v_mill + a * (40.0 + 5.0 * PI);
    assert!((s.volume() - want).abs() <= 1e-9 * want, "volume {} against {want}", s.volume());
    Ok(())
}
