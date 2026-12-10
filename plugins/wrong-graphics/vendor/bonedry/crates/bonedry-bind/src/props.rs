//! 3D Interactive World Props & Articulated Ropes (`rope_3d`, `prop_chest`, `prop_door`).

use crate::rigid::{bind_rigid_assembly, PartInput};
use bonedry_core::{
    Axis, EqualityConstraint, JointKind, Quat, RigGraph, Socket3D, Transform, TriMesh, Vec3,
};
use std::sync::Arc;

fn color_mesh(mut m: TriMesh, rgb: [f32; 3]) -> Arc<TriMesh> {
    m.material.base_color = [rgb[0], rgb[1], rgb[2], 1.0];
    Arc::new(m)
}

/// Build an articulated N-segment 3D rope/chain/bridge from `from` to `to` (pinning `to` when `pin_end` is true).
pub fn build_rope_3d(
    name: impl Into<String>,
    from: Vec3,
    to: Vec3,
    segments: usize,
    radius: f64,
    pin_end: bool,
) -> Result<RigGraph, String> {
    let segs = segments.clamp(2, 24);
    let r = radius.clamp(0.008, 0.12);
    let span = to - from;
    let total_len = span.length().max(0.2);
    let seg_len = total_len / (segs as f64);
    let dir = if span.length_sq() > 1e-12 { span / total_len } else { Vec3::X };
    let rot = Quat::from_rotation_arc(Vec3::Z, dir);

    let mut parts = Vec::with_capacity(segs + 2);
    let a_box = r * 3.0;
    parts.push(PartInput {
        name: "anchor_a".into(),
        mesh: color_mesh(TriMesh::make_box("anchor_a", a_box, a_box, a_box), [0.30, 0.34, 0.40]),
        rest_world: Transform::from_pos(from),
        tags: vec!["anchor".into()],
    });
    for i in 0..segs {
        let mid = from + dir * ((i as f64 + 0.5) * seg_len);
        let col = if i % 2 == 0 { [0.76, 0.58, 0.32] } else { [0.64, 0.46, 0.24] };
        let body_len = (seg_len * 0.85 - 2.0 * r).max(0.02);
        parts.push(PartInput {
            name: format!("seg_{i}"),
            mesh: color_mesh(
                TriMesh::make_capsule(format!("seg_{i}"), r, body_len, 10, 4, Axis::Z),
                col,
            ),
            rest_world: Transform::from_pos_rot(mid, rot),
            tags: vec!["rope".into()],
        });
    }
    if pin_end {
        parts.push(PartInput {
            name: "anchor_b".into(),
            mesh: color_mesh(TriMesh::make_box("anchor_b", a_box, a_box, a_box), [0.30, 0.34, 0.40]),
            rest_world: Transform::from_pos(to),
            tags: vec!["anchor".into()],
        });
    }

    let mut rig = bind_rigid_assembly(name, &parts, Some("anchor_a"), 900.0)?;
    let a_id = rig.link_id("anchor_a").unwrap();
    let mut prev = a_id;
    for i in 0..segs {
        let cur = rig.link_id(&format!("seg_{i}")).unwrap();
        let joint_w = from + dir * ((i as f64) * seg_len);
        rig.add_joint_world(
            format!("j_rope_{i}"),
            prev,
            cur,
            JointKind::Ball {
                swing_limit: Some(1.2),
                twist_limit: Some((-0.8, 0.8)),
            },
            joint_w,
            dir,
            0.08,
        );
        prev = cur;
    }
    if pin_end {
        let b_id = rig.link_id("anchor_b").unwrap();
        rig.links[b_id.0].is_static = true;
        let last_seg = rig.link_id(&format!("seg_{}", segs - 1)).unwrap();
        rig.equalities.push(EqualityConstraint::Connect {
            name: "pin_end".into(),
            link_a: last_seg,
            anchor_a: rig.links[last_seg.0].rest_world.inverse_rigid().transform_point(to),
            link_b: b_id,
            anchor_b: Vec3::ZERO,
            compliance: 0.0,
        });
    }
    Ok(rig)
}

/// Build an articulated 3D treasure chest prop with hinged lid and `loot_spawn` socket.
pub fn build_chest_prop_3d(name: impl Into<String>) -> Result<RigGraph, String> {
    let parts = vec![
        PartInput {
            name: "chest_base".into(),
            mesh: color_mesh(TriMesh::make_box("chest_base", 0.46, 0.72, 0.34), [0.46, 0.28, 0.14]),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.17)),
            tags: vec!["prop".into()],
        },
        PartInput {
            name: "chest_lid".into(),
            mesh: color_mesh(TriMesh::make_box("chest_lid", 0.48, 0.74, 0.16), [0.76, 0.56, 0.20]),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.42)),
            tags: vec!["prop".into(), "lid".into()],
        },
    ];
    let mut rig = bind_rigid_assembly(name, &parts, Some("chest_base"), 650.0)?;
    let base = rig.link_id("chest_base").unwrap();
    let lid = rig.link_id("chest_lid").unwrap();
    rig.add_joint_world(
        "j_lid",
        base,
        lid,
        JointKind::Hinge {
            axis: Vec3::Y,
            range: Some((-2.0, 0.05)),
        },
        Vec3::new(-0.23, 0.0, 0.34),
        Vec3::Y,
        0.15,
    );
    rig.sockets.push(Socket3D {
        name: "loot_spawn".into(),
        parent: base,
        local_offset: Vec3::new(0.0, 0.0, 0.14),
        local_rot: Quat::IDENTITY,
        scale: Vec3::ONE,
    });
    Ok(rig)
}

/// Build an articulated 3D hinged game door + frame with `handle` socket.
pub fn build_door_prop_3d(name: impl Into<String>) -> Result<RigGraph, String> {
    let parts = vec![
        PartInput {
            name: "door_frame".into(),
            mesh: color_mesh(TriMesh::make_box("door_frame", 0.14, 0.10, 2.05), [0.34, 0.36, 0.42]),
            rest_world: Transform::from_pos(Vec3::new(0.0, -0.48, 1.025)),
            tags: vec!["prop".into()],
        },
        PartInput {
            name: "door_panel".into(),
            mesh: color_mesh(TriMesh::make_box("door_panel", 0.06, 0.90, 2.00), [0.58, 0.38, 0.20]),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.02, 1.00)),
            tags: vec!["prop".into(), "door".into()],
        },
    ];
    let mut rig = bind_rigid_assembly(name, &parts, Some("door_frame"), 550.0)?;
    let frame = rig.link_id("door_frame").unwrap();
    let panel = rig.link_id("door_panel").unwrap();
    rig.add_joint_world(
        "j_hinge",
        frame,
        panel,
        JointKind::Hinge {
            axis: Vec3::Z,
            range: Some((-0.15, 2.1)),
        },
        Vec3::new(0.0, -0.43, 1.00),
        Vec3::Z,
        0.15,
    );
    rig.sockets.push(Socket3D {
        name: "handle".into(),
        parent: panel,
        local_offset: Vec3::new(0.05, 0.36, -0.05),
        local_rot: Quat::IDENTITY,
        scale: Vec3::ONE,
    });
    Ok(rig)
}

fn merge_trimeshes(name: impl Into<String>, parts: &[(TriMesh, Vec3)], color: [f32; 3]) -> Arc<TriMesh> {
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    for (m, off) in parts {
        let base = positions.len() as u32;
        for &p in &m.positions {
            positions.push(p + *off);
        }
        for &[a, b, c] in &m.indices {
            indices.push([a + base, b + base, c + base]);
        }
    }
    let mut out = TriMesh::new(name, positions, indices);
    out.material.base_color = [color[0], color[1], color[2], 1.0];
    out.material.metallic = 0.65;
    out.material.roughness = 0.30;
    Arc::new(out)
}

/// Procedural 3D weapon / prop geometry for socket equipping (`sword`, `greatsword`, `axe`, `staff`, `shield`, `rifle`).
/// Returns `(mesh, base_local, tip_local, offhand_grip_local)` with primary hand grip at origin and shaft/blade along `+Z`.
#[allow(clippy::type_complexity)]
pub fn build_weapon_prop_3d(
    preset: &str,
    name: impl Into<String>,
    scale: f64,
    color: Option<[f32; 3]>,
) -> Result<(Arc<TriMesh>, Vec3, Vec3, Option<Vec3>), String> {
    let s = scale.clamp(0.2, 4.0);
    let nm = name.into();
    match preset.to_ascii_lowercase().as_str() {
        "sword" => {
            let parts = vec![
                (TriMesh::make_box("hilt", 0.032 * s, 0.032 * s, 0.20 * s), Vec3::new(0.0, 0.0, -0.02 * s)),
                (TriMesh::make_box("guard", 0.04 * s, 0.22 * s, 0.034 * s), Vec3::new(0.0, 0.0, 0.10 * s)),
                (TriMesh::make_box("blade", 0.022 * s, 0.068 * s, 0.78 * s), Vec3::new(0.0, 0.0, 0.51 * s)),
            ];
            let col = color.unwrap_or([0.78, 0.83, 0.90]);
            Ok((merge_trimeshes(nm, &parts, col), Vec3::new(0.0, 0.0, 0.12 * s), Vec3::new(0.0, 0.0, 0.90 * s), None))
        }
        "greatsword" | "claymore" => {
            let parts = vec![
                (TriMesh::make_box("pommel", 0.052 * s, 0.052 * s, 0.052 * s), Vec3::new(0.0, 0.0, -0.26 * s)),
                (TriMesh::make_box("hilt", 0.036 * s, 0.036 * s, 0.34 * s), Vec3::new(0.0, 0.0, -0.08 * s)),
                (TriMesh::make_box("guard", 0.05 * s, 0.32 * s, 0.045 * s), Vec3::new(0.0, 0.0, 0.12 * s)),
                (TriMesh::make_box("blade", 0.028 * s, 0.105 * s, 1.12 * s), Vec3::new(0.0, 0.0, 0.70 * s)),
            ];
            let col = color.unwrap_or([0.82, 0.85, 0.92]);
            Ok((
                merge_trimeshes(nm, &parts, col),
                Vec3::new(0.0, 0.0, 0.16 * s),
                Vec3::new(0.0, 0.0, 1.26 * s),
                Some(Vec3::new(0.0, 0.0, -0.18 * s)),
            ))
        }
        "axe" | "battleaxe" => {
            let parts = vec![
                (TriMesh::make_box("haft", 0.034 * s, 0.034 * s, 0.96 * s), Vec3::new(0.0, 0.0, 0.34 * s)),
                (TriMesh::make_box("head", 0.032 * s, 0.34 * s, 0.24 * s), Vec3::new(0.0, 0.0, 0.74 * s)),
            ];
            let col = color.unwrap_or([0.66, 0.56, 0.44]);
            Ok((
                merge_trimeshes(nm, &parts, col),
                Vec3::new(0.0, 0.0, 0.56 * s),
                Vec3::new(0.0, 0.0, 0.88 * s),
                Some(Vec3::new(0.0, 0.0, 0.24 * s)),
            ))
        }
        "staff" => {
            let parts = vec![
                (TriMesh::make_capsule("shaft", 0.022 * s, 1.38 * s, 10, 3, Axis::Z), Vec3::new(0.0, 0.0, 0.44 * s)),
                (TriMesh::make_box("orb", 0.11 * s, 0.11 * s, 0.11 * s), Vec3::new(0.0, 0.0, 1.18 * s)),
            ];
            let col = color.unwrap_or([0.62, 0.44, 0.24]);
            Ok((
                merge_trimeshes(nm, &parts, col),
                Vec3::new(0.0, 0.0, 0.60 * s),
                Vec3::new(0.0, 0.0, 1.24 * s),
                Some(Vec3::new(0.0, 0.0, 0.32 * s)),
            ))
        }
        "shield" => {
            let parts = vec![
                (TriMesh::make_box("plate", 0.055 * s, 0.46 * s, 0.58 * s), Vec3::new(0.04 * s, 0.0, 0.0)),
                (TriMesh::make_box("boss", 0.075 * s, 0.14 * s, 0.14 * s), Vec3::new(0.07 * s, 0.0, 0.04 * s)),
            ];
            let col = color.unwrap_or([0.32, 0.48, 0.76]);
            Ok((merge_trimeshes(nm, &parts, col), Vec3::new(0.0, 0.0, -0.24 * s), Vec3::new(0.0, 0.0, 0.28 * s), None))
        }
        "rifle" => {
            let parts = vec![
                (TriMesh::make_box("stock", 0.05 * s, 0.05 * s, 0.30 * s), Vec3::new(0.0, 0.0, -0.14 * s)),
                (TriMesh::make_box("body", 0.06 * s, 0.08 * s, 0.38 * s), Vec3::new(0.0, 0.0, 0.18 * s)),
                (TriMesh::make_capsule("barrel", 0.02 * s, 0.48 * s, 8, 3, Axis::Z), Vec3::new(0.0, 0.0, 0.62 * s)),
            ];
            let col = color.unwrap_or([0.28, 0.31, 0.36]);
            Ok((
                merge_trimeshes(nm, &parts, col),
                Vec3::new(0.0, 0.0, 0.20 * s),
                Vec3::new(0.0, 0.0, 0.88 * s),
                Some(Vec3::new(0.0, 0.0, 0.34 * s)),
            ))
        }
        other => Err(format!(
            "unknown 3D weapon preset '{other}' (expected sword, greatsword, axe, staff, shield, or rifle)"
        )),
    }
}

/// Build an articulated 15-link 3D quadruped rig (`pelvis`, `spine`, `chest`, `neck`, `head`, `tail_1/2`, and 4 legs).
pub fn build_quadruped_rig_3d(name: impl Into<String>) -> Result<RigGraph, String> {
    let body_col = [0.56, 0.46, 0.36];
    let limb_col = [0.46, 0.37, 0.28];
    let accent_col = [0.74, 0.64, 0.50];
    let parts = vec![
        PartInput {
            name: "pelvis".into(),
            mesh: color_mesh(TriMesh::make_capsule("pelvis", 0.13, 0.18, 12, 4, Axis::X), body_col),
            rest_world: Transform::from_pos(Vec3::new(-0.28, 0.0, 0.62)),
            tags: vec!["pelvis".into()],
        },
        PartInput {
            name: "spine".into(),
            mesh: color_mesh(TriMesh::make_capsule("spine", 0.12, 0.22, 12, 4, Axis::X), body_col),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.64)),
            tags: vec!["spine".into()],
        },
        PartInput {
            name: "chest".into(),
            mesh: color_mesh(TriMesh::make_capsule("chest", 0.15, 0.20, 12, 4, Axis::X), accent_col),
            rest_world: Transform::from_pos(Vec3::new(0.28, 0.0, 0.65)),
            tags: vec!["chest".into()],
        },
        PartInput {
            name: "neck".into(),
            mesh: color_mesh(TriMesh::make_capsule("neck", 0.08, 0.18, 10, 4, Axis::Z), accent_col),
            rest_world: Transform::from_pos_rot(
                Vec3::new(0.46, 0.0, 0.78),
                Quat::from_axis_angle(Vec3::Y, 0.45),
            ),
            tags: vec!["neck".into()],
        },
        PartInput {
            name: "head".into(),
            mesh: color_mesh(TriMesh::make_box("head", 0.24, 0.15, 0.15), accent_col),
            rest_world: Transform::from_pos(Vec3::new(0.62, 0.0, 0.88)),
            tags: vec!["head".into()],
        },
        PartInput {
            name: "tail_1".into(),
            mesh: color_mesh(TriMesh::make_capsule("tail_1", 0.045, 0.22, 8, 3, Axis::X), limb_col),
            rest_world: Transform::from_pos(Vec3::new(-0.54, 0.0, 0.64)),
            tags: vec!["tail".into()],
        },
        PartInput {
            name: "tail_2".into(),
            mesh: color_mesh(TriMesh::make_capsule("tail_2", 0.035, 0.22, 8, 3, Axis::X), accent_col),
            rest_world: Transform::from_pos(Vec3::new(-0.78, 0.0, 0.66)),
            tags: vec!["tail".into()],
        },
        // Front-Left & Front-Right legs
        PartInput {
            name: "thigh_FL".into(),
            mesh: color_mesh(TriMesh::make_capsule("thigh_FL", 0.055, 0.24, 10, 3, Axis::Z), limb_col),
            rest_world: Transform::from_pos(Vec3::new(0.32, 0.14, 0.46)),
            tags: vec!["leg_FL".into()],
        },
        PartInput {
            name: "shin_FL".into(),
            mesh: color_mesh(TriMesh::make_capsule("shin_FL", 0.042, 0.26, 10, 3, Axis::Z), limb_col),
            rest_world: Transform::from_pos(Vec3::new(0.32, 0.14, 0.17)),
            tags: vec!["foot_FL".into()],
        },
        PartInput {
            name: "thigh_FR".into(),
            mesh: color_mesh(TriMesh::make_capsule("thigh_FR", 0.055, 0.24, 10, 3, Axis::Z), limb_col),
            rest_world: Transform::from_pos(Vec3::new(0.32, -0.14, 0.46)),
            tags: vec!["leg_FR".into()],
        },
        PartInput {
            name: "shin_FR".into(),
            mesh: color_mesh(TriMesh::make_capsule("shin_FR", 0.042, 0.26, 10, 3, Axis::Z), limb_col),
            rest_world: Transform::from_pos(Vec3::new(0.32, -0.14, 0.17)),
            tags: vec!["foot_FR".into()],
        },
        // Back-Left & Back-Right legs
        PartInput {
            name: "thigh_BL".into(),
            mesh: color_mesh(TriMesh::make_capsule("thigh_BL", 0.062, 0.24, 10, 3, Axis::Z), limb_col),
            rest_world: Transform::from_pos(Vec3::new(-0.30, 0.14, 0.45)),
            tags: vec!["leg_BL".into()],
        },
        PartInput {
            name: "shin_BL".into(),
            mesh: color_mesh(TriMesh::make_capsule("shin_BL", 0.044, 0.26, 10, 3, Axis::Z), limb_col),
            rest_world: Transform::from_pos(Vec3::new(-0.30, 0.14, 0.17)),
            tags: vec!["foot_BL".into()],
        },
        PartInput {
            name: "thigh_BR".into(),
            mesh: color_mesh(TriMesh::make_capsule("thigh_BR", 0.062, 0.24, 10, 3, Axis::Z), limb_col),
            rest_world: Transform::from_pos(Vec3::new(-0.30, -0.14, 0.45)),
            tags: vec!["leg_BR".into()],
        },
        PartInput {
            name: "shin_BR".into(),
            mesh: color_mesh(TriMesh::make_capsule("shin_BR", 0.044, 0.26, 10, 3, Axis::Z), limb_col),
            rest_world: Transform::from_pos(Vec3::new(-0.30, -0.14, 0.17)),
            tags: vec!["foot_BR".into()],
        },
    ];
    let mut rig = bind_rigid_assembly(name, &parts, Some("pelvis"), 850.0)?;
    rig.links[rig.root.0].is_static = false;
    let pairs: &[(&str, &str, &str, Vec3)] = &[
        ("j_spine", "pelvis", "spine", Vec3::new(-0.14, 0.0, 0.63)),
        ("j_chest", "spine", "chest", Vec3::new(0.14, 0.0, 0.65)),
        ("j_neck", "chest", "neck", Vec3::new(0.38, 0.0, 0.72)),
        ("j_head", "neck", "head", Vec3::new(0.54, 0.0, 0.85)),
        ("j_tail1", "pelvis", "tail_1", Vec3::new(-0.42, 0.0, 0.63)),
        ("j_tail2", "tail_1", "tail_2", Vec3::new(-0.66, 0.0, 0.65)),
        ("j_hip_FL", "chest", "thigh_FL", Vec3::new(0.32, 0.14, 0.60)),
        ("j_knee_FL", "thigh_FL", "shin_FL", Vec3::new(0.32, 0.14, 0.32)),
        ("j_hip_FR", "chest", "thigh_FR", Vec3::new(0.32, -0.14, 0.60)),
        ("j_knee_FR", "thigh_FR", "shin_FR", Vec3::new(0.32, -0.14, 0.32)),
        ("j_hip_BL", "pelvis", "thigh_BL", Vec3::new(-0.30, 0.14, 0.59)),
        ("j_knee_BL", "thigh_BL", "shin_BL", Vec3::new(-0.30, 0.14, 0.32)),
        ("j_hip_BR", "pelvis", "thigh_BR", Vec3::new(-0.30, -0.14, 0.59)),
        ("j_knee_BR", "thigh_BR", "shin_BR", Vec3::new(-0.30, -0.14, 0.32)),
    ];
    for &(jn, pn, cn, anchor) in pairs {
        let pid = rig.link_id(pn).unwrap();
        let cid = rig.link_id(cn).unwrap();
        rig.add_joint_world(
            jn,
            pid,
            cid,
            JointKind::Hinge {
                axis: Vec3::Y,
                range: Some((-1.5, 1.5)),
            },
            anchor,
            Vec3::Y,
            0.12,
        );
    }
    Ok(rig)
}
