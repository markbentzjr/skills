//! 2D Interactive World Props & XPBD Ropes (`rope_2d`, `prop_chest`, `prop_sign`).

use crate::d2::rigid::{bind_rigid_2d, PartInput2D};
use bonedry_core::{
    EqualityConstraint2D, JointKind2D, Mesh2D, Rig2D, Shape2D, Socket2D, Transform2D, Vec2,
};
use std::sync::Arc;

fn rect_mesh(name: &str, w: f64, h: f64, rgb: [f32; 3]) -> Arc<Mesh2D> {
    let mut m = Mesh2D::make_rect(name, w, h);
    m.style.fill = [rgb[0], rgb[1], rgb[2], 1.0];
    m.style.stroke = Some(([0.14, 0.16, 0.20, 1.0], 0.008));
    Arc::new(m)
}

/// Build an articulated N-segment 2D XPBD rope, chain, or pinned suspension bridge (`pin_end = true`).
pub fn build_rope_2d(
    name: impl Into<String>,
    from: Vec2,
    to: Vec2,
    segments: usize,
    thickness: f64,
    pin_end: bool,
) -> Result<Rig2D, String> {
    let segs = segments.clamp(2, 24);
    let thick = thickness.clamp(0.015, 0.14);
    let span = to - from;
    let total_len = span.length().max(0.2);
    let seg_len = total_len / (segs as f64);
    let dir = if span.length_sq() > 1e-12 { span / total_len } else { Vec2::X };
    let ang = dir.angle();

    let mut parts = Vec::with_capacity(segs + 2);
    parts.push(PartInput2D {
        name: "anchor_a".into(),
        mesh: Some(rect_mesh("anchor_a", thick * 2.4, thick * 2.4, [0.28, 0.32, 0.38])),
        colliders: vec![Shape2D::Rect {
            center: Vec2::ZERO,
            half_extents: Vec2::splat(thick * 1.2),
        }],
        rest_world: Transform2D::from_pos(from),
        z_order: 2,
        is_static: true,
        restitution: 0.1,
        friction: 0.6,
        density: Some(120.0),
        tags: vec!["anchor".into()],
    });
    for i in 0..segs {
        let mid = from + dir * ((i as f64 + 0.5) * seg_len);
        let col = if i % 2 == 0 { [0.78, 0.58, 0.30] } else { [0.66, 0.48, 0.22] };
        parts.push(PartInput2D {
            name: format!("seg_{i}"),
            mesh: Some(rect_mesh(&format!("seg_{i}"), seg_len * 0.96, thick, col)),
            colliders: vec![Shape2D::Rect {
                center: Vec2::ZERO,
                half_extents: Vec2::new(seg_len * 0.45, thick * 0.5),
            }],
            rest_world: Transform2D::from_pos_angle(mid, ang),
            z_order: 1,
            is_static: false,
            restitution: 0.05,
            friction: 0.6,
            density: Some(60.0),
            tags: vec!["rope".into()],
        });
    }
    if pin_end {
        parts.push(PartInput2D {
            name: "anchor_b".into(),
            mesh: Some(rect_mesh("anchor_b", thick * 2.4, thick * 2.4, [0.28, 0.32, 0.38])),
            colliders: vec![Shape2D::Rect {
                center: Vec2::ZERO,
                half_extents: Vec2::splat(thick * 1.2),
            }],
            rest_world: Transform2D::from_pos(to),
            z_order: 2,
            is_static: true,
            restitution: 0.1,
            friction: 0.6,
            density: Some(120.0),
            tags: vec!["anchor".into()],
        });
    }

    let mut rig = bind_rigid_2d(name, Some("anchor_a"), &parts, 60.0, Vec2::new(0.0, -9.81), None, 100.0)?;
    let a_id = rig.link_id("anchor_a").unwrap();
    let mut prev = a_id;
    for i in 0..segs {
        let cur = rig.link_id(&format!("seg_{i}")).unwrap();
        let jw = from + dir * ((i as f64) * seg_len);
        rig.add_joint_world(
            format!("j_rope_{i}"),
            prev,
            cur,
            JointKind2D::Revolute { range: None },
            jw,
            dir,
            0.0,
        );
        rig.add_contact_exclude(prev, cur);
        prev = cur;
    }
    if pin_end {
        let b_id = rig.link_id("anchor_b").unwrap();
        let last_seg = rig.link_id(&format!("seg_{}", segs - 1)).unwrap();
        rig.add_contact_exclude(last_seg, b_id);
        rig.equalities.push(EqualityConstraint2D::PinConnect {
            name: "pin_end".into(),
            link_a: last_seg,
            anchor_a: rig.links[last_seg.0].rest_world.inverse().transform_point(to),
            link_b: b_id,
            anchor_b: Vec2::ZERO,
            compliance: 0.0,
        });
    }
    Ok(rig)
}

/// Build a 2D side-view hinged treasure chest prop with `loot_spawn` socket.
pub fn build_chest_prop_2d(name: impl Into<String>) -> Result<Rig2D, String> {
    let parts = vec![
        PartInput2D {
            name: "chest_base".into(),
            mesh: Some(rect_mesh("chest_base", 0.56, 0.32, [0.50, 0.30, 0.14])),
            colliders: vec![Shape2D::Rect {
                center: Vec2::ZERO,
                half_extents: Vec2::new(0.28, 0.16),
            }],
            rest_world: Transform2D::from_pos(Vec2::new(0.0, 0.16)),
            z_order: 1,
            is_static: true,
            restitution: 0.1,
            friction: 0.7,
            density: Some(120.0),
            tags: vec!["prop".into()],
        },
        PartInput2D {
            name: "chest_lid".into(),
            mesh: Some(rect_mesh("chest_lid", 0.58, 0.14, [0.84, 0.64, 0.22])),
            colliders: vec![Shape2D::Rect {
                center: Vec2::ZERO,
                half_extents: Vec2::new(0.29, 0.07),
            }],
            rest_world: Transform2D::from_pos(Vec2::new(0.0, 0.39)),
            z_order: 2,
            is_static: false,
            restitution: 0.1,
            friction: 0.6,
            density: Some(60.0),
            tags: vec!["prop".into(), "lid".into()],
        },
    ];
    let mut rig = bind_rigid_2d(name, Some("chest_base"), &parts, 80.0, Vec2::new(0.0, -9.81), Some(0.0), 100.0)?;
    let base = rig.link_id("chest_base").unwrap();
    let lid = rig.link_id("chest_lid").unwrap();
    rig.add_joint_world(
        "j_lid",
        base,
        lid,
        JointKind2D::Revolute {
            range: Some((-0.05, 1.95)),
        },
        Vec2::new(-0.28, 0.32),
        Vec2::X,
        0.0,
    );
    rig.add_contact_exclude(base, lid);
    rig.sockets.push(Socket2D {
        name: "loot_spawn".into(),
        parent: base,
        local_offset: Vec2::new(0.0, 0.14),
        local_angle: 0.0,
        scale: Vec2::ONE,
    });
    Ok(rig)
}

/// Build a 2D swinging tavern sign suspended from a wooden wall bracket.
pub fn build_sign_prop_2d(name: impl Into<String>) -> Result<Rig2D, String> {
    let parts = vec![
        PartInput2D {
            name: "bracket".into(),
            mesh: Some(rect_mesh("bracket", 0.72, 0.07, [0.30, 0.32, 0.36])),
            colliders: vec![Shape2D::Rect {
                center: Vec2::ZERO,
                half_extents: Vec2::new(0.36, 0.035),
            }],
            rest_world: Transform2D::from_pos(Vec2::new(0.0, 1.20)),
            z_order: 2,
            is_static: true,
            restitution: 0.1,
            friction: 0.5,
            density: Some(120.0),
            tags: vec!["prop".into()],
        },
        PartInput2D {
            name: "chain".into(),
            mesh: Some(rect_mesh("chain", 0.035, 0.28, [0.54, 0.58, 0.64])),
            colliders: vec![Shape2D::Rect {
                center: Vec2::ZERO,
                half_extents: Vec2::new(0.0175, 0.14),
            }],
            rest_world: Transform2D::from_pos(Vec2::new(0.0, 1.025)),
            z_order: 0,
            is_static: false,
            restitution: 0.1,
            friction: 0.4,
            density: Some(40.0),
            tags: vec!["rope".into()],
        },
        PartInput2D {
            name: "sign_board".into(),
            mesh: Some(rect_mesh("sign_board", 0.58, 0.34, [0.78, 0.54, 0.24])),
            colliders: vec![Shape2D::Rect {
                center: Vec2::ZERO,
                half_extents: Vec2::new(0.29, 0.17),
            }],
            rest_world: Transform2D::from_pos(Vec2::new(0.0, 0.715)),
            z_order: 1,
            is_static: false,
            restitution: 0.1,
            friction: 0.5,
            density: Some(55.0),
            tags: vec!["prop".into()],
        },
    ];
    let mut rig = bind_rigid_2d(name, Some("bracket"), &parts, 55.0, Vec2::new(0.0, -9.81), None, 100.0)?;
    let br = rig.link_id("bracket").unwrap();
    let ch = rig.link_id("chain").unwrap();
    let sb = rig.link_id("sign_board").unwrap();
    rig.add_joint_world("j_top", br, ch, JointKind2D::Revolute { range: None }, Vec2::new(0.0, 1.165), Vec2::X, 0.0);
    rig.add_joint_world("j_board", ch, sb, JointKind2D::Revolute { range: None }, Vec2::new(0.0, 0.885), Vec2::X, 0.0);
    rig.add_contact_exclude(br, ch);
    rig.add_contact_exclude(ch, sb);
    rig.add_contact_exclude(br, sb);
    Ok(rig)
}

fn poly_weapon_2d(name: impl Into<String>, pts: Vec<Vec2>, color: [f32; 3]) -> Arc<Mesh2D> {
    let mut m = Mesh2D::make_polygon(name, &pts);
    m.style.fill = [color[0], color[1], color[2], 1.0];
    m.style.stroke = Some(([0.12, 0.14, 0.18, 1.0], 0.012));
    Arc::new(m)
}

/// Procedural 2D weapon / prop geometry for socket equipping (`sword`, `greatsword`, `axe`, `staff`, `shield`, `rifle`).
/// Returns `(mesh, base_local, tip_local, offhand_grip_local)` with primary hand grip at origin and blade along `+X`.
#[allow(clippy::type_complexity)]
pub fn build_weapon_prop_2d(
    preset: &str,
    name: impl Into<String>,
    scale: f64,
    color: Option<[f32; 3]>,
) -> Result<(Arc<Mesh2D>, Vec2, Vec2, Option<Vec2>), String> {
    let s = scale.clamp(0.2, 4.0);
    let nm = name.into();
    match preset.to_ascii_lowercase().as_str() {
        "sword" => {
            let pts = vec![
                Vec2::new(-0.12 * s, -0.022 * s),
                Vec2::new(0.08 * s, -0.022 * s),
                Vec2::new(0.08 * s, -0.10 * s),
                Vec2::new(0.13 * s, -0.10 * s),
                Vec2::new(0.13 * s, -0.036 * s),
                Vec2::new(0.76 * s, -0.028 * s),
                Vec2::new(0.88 * s, 0.0),
                Vec2::new(0.76 * s, 0.028 * s),
                Vec2::new(0.13 * s, 0.036 * s),
                Vec2::new(0.13 * s, 0.10 * s),
                Vec2::new(0.08 * s, 0.10 * s),
                Vec2::new(0.08 * s, 0.022 * s),
                Vec2::new(-0.12 * s, 0.022 * s),
            ];
            let col = color.unwrap_or([0.80, 0.85, 0.92]);
            Ok((poly_weapon_2d(nm, pts, col), Vec2::new(0.12 * s, 0.0), Vec2::new(0.88 * s, 0.0), None))
        }
        "greatsword" | "claymore" => {
            let pts = vec![
                Vec2::new(-0.26 * s, -0.028 * s),
                Vec2::new(0.10 * s, -0.028 * s),
                Vec2::new(0.10 * s, -0.15 * s),
                Vec2::new(0.16 * s, -0.15 * s),
                Vec2::new(0.16 * s, -0.056 * s),
                Vec2::new(1.08 * s, -0.044 * s),
                Vec2::new(1.24 * s, 0.0),
                Vec2::new(1.08 * s, 0.044 * s),
                Vec2::new(0.16 * s, 0.056 * s),
                Vec2::new(0.16 * s, 0.15 * s),
                Vec2::new(0.10 * s, 0.15 * s),
                Vec2::new(0.10 * s, 0.028 * s),
                Vec2::new(-0.26 * s, 0.028 * s),
            ];
            let col = color.unwrap_or([0.84, 0.88, 0.95]);
            Ok((
                poly_weapon_2d(nm, pts, col),
                Vec2::new(0.16 * s, 0.0),
                Vec2::new(1.24 * s, 0.0),
                Some(Vec2::new(-0.18 * s, 0.0)),
            ))
        }
        "axe" | "battleaxe" => {
            let pts = vec![
                Vec2::new(-0.14 * s, -0.024 * s),
                Vec2::new(0.62 * s, -0.024 * s),
                Vec2::new(0.58 * s, -0.16 * s),
                Vec2::new(0.84 * s, -0.13 * s),
                Vec2::new(0.88 * s, 0.0),
                Vec2::new(0.84 * s, 0.13 * s),
                Vec2::new(0.58 * s, 0.16 * s),
                Vec2::new(0.62 * s, 0.024 * s),
                Vec2::new(-0.14 * s, 0.024 * s),
            ];
            let col = color.unwrap_or([0.68, 0.56, 0.42]);
            Ok((
                poly_weapon_2d(nm, pts, col),
                Vec2::new(0.55 * s, 0.0),
                Vec2::new(0.88 * s, 0.0),
                Some(Vec2::new(0.22 * s, 0.0)),
            ))
        }
        "staff" => {
            let pts = vec![
                Vec2::new(-0.24 * s, -0.024 * s),
                Vec2::new(1.08 * s, -0.024 * s),
                Vec2::new(1.16 * s, -0.08 * s),
                Vec2::new(1.26 * s, 0.0),
                Vec2::new(1.16 * s, 0.08 * s),
                Vec2::new(1.08 * s, 0.024 * s),
                Vec2::new(-0.24 * s, 0.024 * s),
            ];
            let col = color.unwrap_or([0.64, 0.46, 0.24]);
            Ok((
                poly_weapon_2d(nm, pts, col),
                Vec2::new(0.60 * s, 0.0),
                Vec2::new(1.26 * s, 0.0),
                Some(Vec2::new(0.30 * s, 0.0)),
            ))
        }
        "shield" => {
            let pts = vec![
                Vec2::new(-0.04 * s, -0.22 * s),
                Vec2::new(0.08 * s, -0.22 * s),
                Vec2::new(0.14 * s, 0.0),
                Vec2::new(0.08 * s, 0.22 * s),
                Vec2::new(-0.04 * s, 0.22 * s),
            ];
            let col = color.unwrap_or([0.32, 0.48, 0.78]);
            Ok((poly_weapon_2d(nm, pts, col), Vec2::new(0.0, -0.20 * s), Vec2::new(0.0, 0.20 * s), None))
        }
        "rifle" => {
            let pts = vec![
                Vec2::new(-0.24 * s, -0.05 * s),
                Vec2::new(0.04 * s, -0.04 * s),
                Vec2::new(0.36 * s, -0.03 * s),
                Vec2::new(0.36 * s, -0.018 * s),
                Vec2::new(0.86 * s, -0.018 * s),
                Vec2::new(0.86 * s, 0.022 * s),
                Vec2::new(0.36 * s, 0.022 * s),
                Vec2::new(0.36 * s, 0.055 * s),
                Vec2::new(-0.24 * s, 0.04 * s),
            ];
            let col = color.unwrap_or([0.28, 0.32, 0.38]);
            Ok((
                poly_weapon_2d(nm, pts, col),
                Vec2::new(0.18 * s, 0.0),
                Vec2::new(0.86 * s, 0.0),
                Some(Vec2::new(0.32 * s, 0.0)),
            ))
        }
        other => Err(format!(
            "unknown 2D weapon preset '{other}' (expected sword, greatsword, axe, staff, shield, or rifle)"
        )),
    }
}
