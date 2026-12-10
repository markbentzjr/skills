//! Built-in semantic-tagged 2D procedural rigs (`biped_2d`, `quadruped_2d`, `ragdoll_2d`,
//! `car_2d`, `plant_2d`) ready for 2D IK, physics simulation, walk cycles, and export.

use crate::d2::inertia::compute_shape2d_inertia;
use bonedry_core::{
    IkConstraint2D, IkSolver2DKind, JointKind2D, Link2D, LinkId, Mesh2D, Rig2D, Rot2, Shape2D,
    Transform2D, Vec2,
};
use std::sync::Arc;

fn attach_capsule_visual(
    rig: &mut Rig2D,
    lid: LinkId,
    radius: f64,
    rgb: [f32; 3],
    density: f64,
) {
    let len = rig.links[lid.0].bone_length.unwrap_or(0.2);
    let mut mesh = Mesh2D::make_capsule(&rig.links[lid.0].name, radius, len, false, 10)
        .with_color(rgb[0], rgb[1], rgb[2]);
    // Shift capsule so bone head sits at local (0, 0) and tail at (len, 0)
    let shift = Transform2D::from_pos(Vec2::new(0.5 * len, 0.0));
    mesh = mesh.transformed(&shift);
    let col = Shape2D::Capsule {
        a: Vec2::ZERO,
        b: Vec2::new(len, 0.0),
        radius,
    };
    rig.links[lid.0].inertial = compute_shape2d_inertia(&col, density);
    rig.links[lid.0].colliders = vec![col];
    rig.links[lid.0].mesh = Some(Arc::new(mesh));
}

/// Build a layered side-view or front-view 2D biped character with semantic tags,
/// proper painter's `z_order` (back limbs < torso < front limbs), cape secondary chain,
/// and 2-bone IK leg constraints grounded at `y = 0`.
#[must_use]
pub fn build_biped_2d(name: impl Into<String>, style: &str) -> Rig2D {
    let mut rig = Rig2D::new(name);
    rig.ground_y = Some(0.0);
    let front = style.eq_ignore_ascii_case("front");
    let dx_leg = if front { 0.10 } else { 0.0 };
    let dx_arm = if front { 0.16 } else { 0.0 };

    // Colors: warm coral front limbs, cool slate back limbs, bright torso & cape
    let col_back = [0.24, 0.34, 0.48];
    let col_torso = [0.26, 0.62, 0.86];
    let col_head = [0.95, 0.80, 0.66];
    let col_front = [0.90, 0.44, 0.24];
    let col_cape = [0.78, 0.20, 0.28];

    // Core spine
    let pelvis = rig.add_bone_world(
        "pelvis",
        None,
        Vec2::new(0.0, 0.84),
        Vec2::new(0.0, 1.00),
        0,
        Some("pelvis".into()),
    );
    rig.links[pelvis.0].is_static = false;
    attach_capsule_visual(&mut rig, pelvis, 0.085, col_torso, 120.0);

    let torso = rig.add_bone_world(
        "torso",
        Some(pelvis),
        Vec2::new(0.0, 1.00),
        Vec2::new(0.0, 1.38),
        1,
        Some("spine".into()),
    );
    attach_capsule_visual(&mut rig, torso, 0.095, col_torso, 120.0);

    let head = rig.add_bone_world(
        "head",
        Some(torso),
        Vec2::new(0.0, 1.40),
        Vec2::new(0.0, 1.62),
        2,
        Some("head".into()),
    );
    let head_mesh = Mesh2D::make_circle("head", 0.125, 24)
        .with_color(col_head[0], col_head[1], col_head[2])
        .transformed(&Transform2D::from_pos(Vec2::new(0.11, 0.0)));
    let head_col = Shape2D::Circle { center: Vec2::new(0.11, 0.0), radius: 0.125 };
    rig.links[head.0].inertial = compute_shape2d_inertia(&head_col, 100.0);
    rig.links[head.0].colliders = vec![head_col];
    rig.links[head.0].mesh = Some(Arc::new(head_mesh));

    // Back leg (L) — z_order negative
    let thigh_l = rig.add_bone_world(
        "thigh_L",
        Some(pelvis),
        Vec2::new(-dx_leg, 0.84),
        Vec2::new(-dx_leg + 0.02, 0.44),
        -3,
        Some("leg_L".into()),
    );
    attach_capsule_visual(&mut rig, thigh_l, 0.055, col_back, 100.0);

    let shin_l = rig.add_bone_world(
        "shin_L",
        Some(thigh_l),
        Vec2::new(-dx_leg + 0.02, 0.44),
        Vec2::new(-dx_leg, 0.06),
        -2,
        Some("shin_L".into()),
    );
    attach_capsule_visual(&mut rig, shin_l, 0.044, col_back, 90.0);

    let foot_l = rig.add_bone_world(
        "foot_L",
        Some(shin_l),
        Vec2::new(-dx_leg, 0.06),
        Vec2::new(-dx_leg + 0.14, 0.04),
        -2,
        Some("foot_L".into()),
    );
    attach_capsule_visual(&mut rig, foot_l, 0.036, col_back, 80.0);

    // Front leg (R) — z_order positive
    let thigh_r = rig.add_bone_world(
        "thigh_R",
        Some(pelvis),
        Vec2::new(dx_leg, 0.84),
        Vec2::new(dx_leg + 0.02, 0.44),
        3,
        Some("leg_R".into()),
    );
    attach_capsule_visual(&mut rig, thigh_r, 0.055, col_front, 100.0);

    let shin_r = rig.add_bone_world(
        "shin_R",
        Some(thigh_r),
        Vec2::new(dx_leg + 0.02, 0.44),
        Vec2::new(dx_leg, 0.06),
        4,
        Some("shin_R".into()),
    );
    attach_capsule_visual(&mut rig, shin_r, 0.044, col_front, 90.0);

    let foot_r = rig.add_bone_world(
        "foot_R",
        Some(shin_r),
        Vec2::new(dx_leg, 0.06),
        Vec2::new(dx_leg + 0.14, 0.04),
        4,
        Some("foot_R".into()),
    );
    attach_capsule_visual(&mut rig, foot_r, 0.036, col_front, 80.0);

    // Back arm (L)
    let arm_l = rig.add_bone_world(
        "upper_arm_L",
        Some(torso),
        Vec2::new(-dx_arm, 1.34),
        Vec2::new(-dx_arm - 0.04, 1.04),
        -4,
        Some("arm_L".into()),
    );
    attach_capsule_visual(&mut rig, arm_l, 0.040, col_back, 75.0);

    let forearm_l = rig.add_bone_world(
        "forearm_L",
        Some(arm_l),
        Vec2::new(-dx_arm - 0.04, 1.04),
        Vec2::new(-dx_arm + 0.04, 0.78),
        -4,
        Some("forearm_L".into()),
    );
    attach_capsule_visual(&mut rig, forearm_l, 0.034, col_back, 65.0);

    // Front arm (R)
    let arm_r = rig.add_bone_world(
        "upper_arm_R",
        Some(torso),
        Vec2::new(dx_arm, 1.34),
        Vec2::new(dx_arm - 0.04, 1.04),
        5,
        Some("arm_R".into()),
    );
    attach_capsule_visual(&mut rig, arm_r, 0.040, col_front, 75.0);

    let forearm_r = rig.add_bone_world(
        "forearm_R",
        Some(arm_r),
        Vec2::new(dx_arm - 0.04, 1.04),
        Vec2::new(dx_arm + 0.04, 0.78),
        6,
        Some("forearm_R".into()),
    );
    attach_capsule_visual(&mut rig, forearm_r, 0.034, col_front, 65.0);

    // Genuine flared 2D XPBD cloth cloak pinned behind the shoulders (replaces skinny stick chain)
    let cape = bonedry_core::ClothGarment2D::make_cape_2d(
        "cape",
        torso,
        rig.links[torso.0].rest_world,
        Vec2::new(-0.04, 1.35),
        0.08,
        0.30,
        0.72,
        4,
        7,
        -5,
        [col_cape[0], col_cape[1], col_cape[2], 1.0],
        bonedry_core::ClothMaterial::cape(),
    );
    rig.cloths.push(cape);

    // Declarative 2-bone IK constraints for legs (hip->foot points -Y, so CCW bend=+1 bends knees forward +X!)
    rig.ik_constraints.push(IkConstraint2D {
        name: "ik_leg_L".into(),
        bones: vec![thigh_l, shin_l],
        target_world: Vec2::new(-dx_leg, 0.06),
        bend_dir: 1,
        softness: 0.02,
        stretch: false,
        max_stretch: 1.0,
        mix: 1.0,
        solver: IkSolver2DKind::TwoBone,
    });
    rig.ik_constraints.push(IkConstraint2D {
        name: "ik_leg_R".into(),
        bones: vec![thigh_r, shin_r],
        target_world: Vec2::new(dx_leg, 0.06),
        bend_dir: 1,
        softness: 0.02,
        stretch: false,
        max_stretch: 1.0,
        mix: 1.0,
        solver: IkSolver2DKind::TwoBone,
    });

    // Exclude internal self-contacts between torso/limbs at rest
    let all_ids: Vec<LinkId> = rig.links.iter().map(|l| l.id).collect();
    for i in 0..all_ids.len() {
        for j in (i + 1)..all_ids.len() {
            rig.add_contact_exclude(all_ids[i], all_ids[j]);
        }
    }

    rig
}

/// Build a 2D physics ragdoll with revolute joint limits and grounded collisions.
#[must_use]
pub fn build_ragdoll_2d(name: impl Into<String>) -> Rig2D {
    let mut rig = build_biped_2d(name, "side");
    // Lift slightly above ground so `simulate_2d` produces a dramatic drop & tumble
    let lift = Vec2::new(0.0, 0.45);
    for link in &mut rig.links {
        link.rest_world.pos += lift;
        link.is_static = false;
        link.restitution = 0.25;
        link.friction = 0.65;
    }
    for cloth in &mut rig.cloths {
        for p in &mut cloth.rest_positions {
            *p += lift;
        }
    }
    for j in &mut rig.joints {
        let cname = rig.links[j.child.0].name.as_str();
        let range = if cname.starts_with("shin_") {
            Some((-2.1, 0.05))
        } else if cname.starts_with("forearm_") {
            Some((-0.05, 2.2))
        } else if cname == "head" {
            Some((-0.65, 0.65))
        } else if j.name.contains("cape") {
            None
        } else {
            Some((-1.4, 1.4))
        };
        j.kind = JointKind2D::Revolute { range };
        j.damping = 0.18;
    }

    // Fine-grained self-collision tuning: allow arms/legs/head to collide with torso & non-adjacent parts,
    // excluding only adjacent joint pairs, cape, and mirrored L/R overlapping limbs!
    rig.contact_excludes.clear();
    let joint_pairs: Vec<(LinkId, LinkId)> = rig.joints.iter().map(|j| (j.parent, j.child)).collect();
    for (p, c) in joint_pairs {
        rig.add_contact_exclude(p, c);
    }
    let overlap_groups: &[&[&str]] = &[
        &["pelvis", "torso", "head", "cape_1", "cape_2"],
        &["thigh_L", "thigh_R", "pelvis"],
        &["shin_L", "shin_R", "foot_L", "foot_R"],
        &["upper_arm_L", "upper_arm_R", "torso", "cape_1", "cape_2"],
        &["forearm_L", "forearm_R", "cape_1", "cape_2"],
    ];
    for group in overlap_groups {
        let ids: Vec<LinkId> = group.iter().filter_map(|n| rig.link_id(n)).collect();
        for i in 0..ids.len() {
            for j in (i + 1)..ids.len() {
                rig.add_contact_exclude(ids[i], ids[j]);
            }
        }
    }
    rig
}

/// Build a side-view 2D quadruped (wolf/dog morphology) with semantic limb tags and tail chain.
#[must_use]
pub fn build_quadruped_2d(name: impl Into<String>) -> Rig2D {
    let mut rig = Rig2D::new(name);
    rig.ground_y = Some(0.0);

    let col_body = [0.76, 0.52, 0.28];
    let col_far = [0.52, 0.34, 0.18];
    let col_near = [0.86, 0.64, 0.36];

    let pelvis = rig.add_bone_world("pelvis", None, Vec2::new(-0.32, 0.56), Vec2::new(0.0, 0.58), 0, Some("pelvis".into()));
    rig.links[pelvis.0].is_static = false;
    attach_capsule_visual(&mut rig, pelvis, 0.085, col_body, 110.0);

    let chest = rig.add_bone_world("chest", Some(pelvis), Vec2::new(0.0, 0.58), Vec2::new(0.32, 0.62), 1, Some("spine".into()));
    attach_capsule_visual(&mut rig, chest, 0.095, col_body, 110.0);

    let neck = rig.add_bone_world("neck", Some(chest), Vec2::new(0.30, 0.64), Vec2::new(0.46, 0.80), 2, Some("neck".into()));
    attach_capsule_visual(&mut rig, neck, 0.055, col_body, 80.0);

    let head = rig.add_bone_world("head", Some(neck), Vec2::new(0.46, 0.80), Vec2::new(0.66, 0.78), 3, Some("head".into()));
    attach_capsule_visual(&mut rig, head, 0.065, col_near, 80.0);

    let tail1 = rig.add_bone_world("tail_1", Some(pelvis), Vec2::new(-0.32, 0.58), Vec2::new(-0.52, 0.64), -1, Some("tail".into()));
    attach_capsule_visual(&mut rig, tail1, 0.028, col_far, 35.0);
    let tail2 = rig.add_bone_world("tail_2", Some(tail1), Vec2::new(-0.52, 0.64), Vec2::new(-0.70, 0.72), -1, Some("tail".into()));
    attach_capsule_visual(&mut rig, tail2, 0.022, col_far, 25.0);

    // 4 legs (BL/FL far, BR/FR near)
    let legs = [
        ("thigh_BL", "shin_BL", pelvis, Vec2::new(-0.26, 0.54), -3, col_far, "leg_L", "foot_L"),
        ("thigh_BR", "shin_BR", pelvis, Vec2::new(-0.24, 0.54), 3, col_near, "leg_R", "foot_R"),
        ("thigh_FL", "shin_FL", chest, Vec2::new(0.24, 0.56), -2, col_far, "arm_L", "hand_L"),
        ("thigh_FR", "shin_FR", chest, Vec2::new(0.26, 0.56), 4, col_near, "arm_R", "hand_R"),
    ];
    for (u_name, l_name, parent, hip, z, col, u_tag, l_tag) in legs {
        let knee = hip + Vec2::new(-0.03, -0.25);
        let foot = Vec2::new(hip.x, 0.04);
        let u = rig.add_bone_world(u_name, Some(parent), hip, knee, z, Some(u_tag.into()));
        attach_capsule_visual(&mut rig, u, 0.042, col, 85.0);
        let l = rig.add_bone_world(l_name, Some(u), knee, foot, z, Some(l_tag.into()));
        attach_capsule_visual(&mut rig, l, 0.034, col, 75.0);
    }

    let n = rig.links.len();
    for i in 0..n {
        for j in (i + 1)..n {
            rig.add_contact_exclude(LinkId(i), LinkId(j));
        }
    }
    rig
}

/// Build a 2D physics buggy with spring-damped `Wheel` suspension joints on `ground_y = 0`.
#[must_use]
pub fn build_car_2d(name: impl Into<String>) -> Rig2D {
    let mut rig = Rig2D::new(name);
    rig.ground_y = Some(0.0);
    rig.ground_friction = 0.85;

    let chassis_mesh = Mesh2D::make_rounded_rect("chassis", 1.20, 0.34, 0.06, 4)
        .with_color(0.24, 0.56, 0.86);
    let chassis_col = Shape2D::Rect {
        center: Vec2::ZERO,
        half_extents: Vec2::new(0.60, 0.17),
    };
    let chassis_id = LinkId(0);
    rig.links.push(Link2D {
        id: chassis_id,
        name: "chassis".into(),
        mesh: Some(Arc::new(chassis_mesh)),
        colliders: vec![chassis_col.clone()],
        rest_world: Transform2D::from_pos(Vec2::new(0.0, 0.56)),
        bone_length: None,
        z_order: 1,
        inertial: compute_shape2d_inertia(&chassis_col, 140.0),
        is_static: false,
        restitution: 0.15,
        friction: 0.5,
        inherit_rotation: true,
        inherit_scale: true,
        tags: vec!["chassis".into()],
    });
    rig.root = chassis_id;

    for (w_name, wx) in [("wheel_rear", -0.42), ("wheel_front", 0.42)] {
        let wid = LinkId(rig.links.len());
        let w_mesh = Mesh2D::make_circle(w_name, 0.20, 24).with_color(0.22, 0.24, 0.28);
        let w_col = Shape2D::Circle { center: Vec2::ZERO, radius: 0.20 };
        rig.links.push(Link2D {
            id: wid,
            name: w_name.into(),
            mesh: Some(Arc::new(w_mesh)),
            colliders: vec![w_col.clone()],
            rest_world: Transform2D::from_pos_rot(Vec2::new(wx, 0.24), Rot2::IDENTITY),
            bone_length: None,
            z_order: 2,
            inertial: compute_shape2d_inertia(&w_col, 120.0),
            is_static: false,
            restitution: 0.25,
            friction: 0.95,
            inherit_rotation: true,
            inherit_scale: true,
            tags: vec!["wheel".into()],
        });
        rig.add_joint_world(
            format!("j_{w_name}"),
            chassis_id,
            wid,
            JointKind2D::Wheel {
                axis: Vec2::Y,
                suspension_stiffness: 900.0,
                suspension_damping: 35.0,
                range: Some((-0.14, 0.14)),
            },
            Vec2::new(wx, 0.24),
            Vec2::Y,
            0.05,
        );
    }

    rig
}

/// Build a 2D cantilever plant/fern with trunk and branching fronds for `wind_sway`.
#[must_use]
pub fn build_plant_2d(name: impl Into<String>) -> Rig2D {
    let mut rig = Rig2D::new(name);
    rig.ground_y = Some(0.0);

    let col_stem = [0.22, 0.58, 0.30];
    let col_leaf = [0.34, 0.78, 0.40];

    let s0 = rig.add_bone_world("stem_0", None, Vec2::new(0.0, 0.0), Vec2::new(0.0, 0.35), 0, Some("trunk".into()));
    attach_capsule_visual(&mut rig, s0, 0.032, col_stem, 60.0);
    let s1 = rig.add_bone_world("stem_1", Some(s0), Vec2::new(0.0, 0.35), Vec2::new(0.02, 0.70), 0, Some("trunk".into()));
    attach_capsule_visual(&mut rig, s1, 0.026, col_stem, 50.0);
    let s2 = rig.add_bone_world("stem_2", Some(s1), Vec2::new(0.02, 0.70), Vec2::new(0.0, 1.02), 0, Some("trunk".into()));
    attach_capsule_visual(&mut rig, s2, 0.020, col_stem, 40.0);

    let f_l1 = rig.add_bone_world("frond_L1", Some(s1), Vec2::new(0.01, 0.55), Vec2::new(-0.30, 0.68), 1, Some("branch".into()));
    attach_capsule_visual(&mut rig, f_l1, 0.024, col_leaf, 25.0);
    let f_r1 = rig.add_bone_world("frond_R1", Some(s1), Vec2::new(0.01, 0.55), Vec2::new(0.32, 0.66), 1, Some("branch".into()));
    attach_capsule_visual(&mut rig, f_r1, 0.024, col_leaf, 25.0);
    let f_l2 = rig.add_bone_world("frond_L2", Some(s2), Vec2::new(0.01, 0.88), Vec2::new(-0.24, 1.06), 2, Some("branch".into()));
    attach_capsule_visual(&mut rig, f_l2, 0.020, col_leaf, 20.0);
    let f_r2 = rig.add_bone_world("frond_R2", Some(s2), Vec2::new(0.01, 0.88), Vec2::new(0.26, 1.04), 2, Some("branch".into()));
    attach_capsule_visual(&mut rig, f_r2, 0.020, col_leaf, 20.0);

    rig
}
