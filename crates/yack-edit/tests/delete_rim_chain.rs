// yack: brep-bench edit/rounded-box-top-rim-chain-deleted at yack-edit's level: the native delete_faces against a closed form (w-h5).
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::f64::consts::PI;
use yack_build::primitive;
use yack_geom::Surface;
use yack_math::kernel::{Frame, Vec3};
use yack_measure as measure;
use yack_topo::{Brep, FaceId};

/// A 20 x 12 x 8 block, its four vertical edges rounded 3, then its top face's whole outline rounded 1 (cylinders along the
/// straight rim, tori at the corners).
fn rimmed() -> Brep {
    let b = primitive::block(&Frame::WORLD, Vec3::new(20.0, 12.0, 8.0), "b").unwrap();
    let at = |b: &Brep, p: Vec3| {
        b.edge_ids()
            .find(|&e| {
                let x = b.edge(e);
                x.curve.as_ref().is_some_and(|c| c.eval(0.5 * (x.range.0 + x.range.1)).dist(p) < 1e-6)
            })
            .unwrap()
    };
    let sides: Vec<_> = [(0.0, 0.0), (20.0, 0.0), (20.0, 12.0), (0.0, 12.0)].iter().map(|&(x, y)| at(&b, Vec3::new(x, y, 4.0))).collect();
    let b = yack_blend::fillet_edges(&b, &sides, 3.0, "r").unwrap();
    let top = b
        .face_ids()
        .find(|&f| matches!(&b.face(f).surface, Surface::Plane(p) if (p.frame.origin.z - 8.0).abs() < 1e-9 && p.frame.z.z > 0.5))
        .unwrap();
    let rim: Vec<_> = b.face(top).loops.iter().flat_map(|&lp| b.lp(lp).coedges.iter().map(|&c| b.coedge(c).edge).collect::<Vec<_>>()).collect();
    yack_blend::fillet_edges(&b, &rim, 1.0, "t").unwrap()
}

fn chain(b: &Brep) -> Vec<FaceId> {
    b.face_ids()
        .filter(|&f| match &b.face(f).surface {
            Surface::Cylinder(c) => c.radius < 2.0,
            Surface::Torus(_) => true,
            _ => false,
        })
        .collect()
}

/// The result: the block with four vertical edges rounded 3: 20*12*8 - 4 * 8 * 9 * (1 - pi/4).
const WANT: f64 = 20.0 * 12.0 * 8.0 - 4.0 * 8.0 * 9.0 * (1.0 - PI / 4.0);

/// The whole chain deleted heals to the block with its corners rounded (the prism of the chain's lower rim, rim_prism.rs).
#[test]
fn a_rounded_boxs_top_rim_chain_deleted_leaves_the_box_with_its_corners_rounded() {
    let r = rimmed();
    let healed = yack_edit::delete_faces(&r, &chain(&r)).expect("the native delete_faces declined");
    assert!((measure::volume(&healed) - WANT).abs() < 1e-6 * WANT, "{} against {WANT}", measure::volume(&healed));
}

/// Deleting one corner torus of the rimmed box is refused: its neighbours that read as "in front" are rounds tangent to it, which say nothing of
/// which side the gap lies on; the answer used to lose 3.2 of volume where the delete must add material.
#[test]
fn deleting_one_corner_round_of_a_rimmed_box_is_refused_not_answered_with_less_volume() {
    let r = rimmed();
    let tori: Vec<_> = r.face_ids().filter(|&f| matches!(r.face(f).surface, Surface::Torus(_))).collect();
    let one = tori.first().copied().unwrap();
    let got = yack_edit::delete_faces(&r, &[one]);
    assert!(matches!(got, Err(yack_base::kernel::Error::Unsupported(_))), "{:?}", got.map(|b| measure::volume(&b)));
}

/// Prints what the native delete_faces does to parts of the chain (run with --nocapture); asserts only what is already true:
/// the rounded solid's volume is the closed form's less what the rim round takes off.
#[test]
fn probe_what_delete_faces_does_to_parts_of_the_chain() {
    let r = rimmed();
    let v0 = measure::volume(&r);
    assert!(v0 < WANT);
    let all = chain(&r);
    let kind = |f: FaceId| match &r.face(f).surface {
        Surface::Cylinder(_) => "cyl",
        Surface::Torus(_) => "tor",
        _ => "?",
    };
    eprintln!("PROBE rimmed volume {v0}, want {WANT}, chain {} faces", all.len());
    let mut cases: Vec<(String, Vec<FaceId>)> = vec![("whole chain".into(), all.clone())];
    for &f in &all {
        cases.push((format!("one {} {:?}", kind(f), f), vec![f]));
    }
    let cyls: Vec<_> = all.iter().copied().filter(|&f| kind(f) == "cyl").collect();
    cases.push(("all four straight rounds".into(), cyls));
    for (name, faces) in cases {
        match yack_edit::delete_faces(&r, &faces) {
            Ok(h) => eprintln!("PROBE {name}: volume {} (gain {}), {} faces", measure::volume(&h), measure::volume(&h) - v0, h.face_ids().count()),
            Err(e) => eprintln!("PROBE {name}: {e:?}"),
        }
    }
}
