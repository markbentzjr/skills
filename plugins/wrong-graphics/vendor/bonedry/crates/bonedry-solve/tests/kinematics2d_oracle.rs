use bonedry_bind::{bind_rigid_2d, PartInput2D};
use bonedry_core::{
    EqualityConstraint2D, JointKind2D, Mesh2D, Rig2D, Shape2D, Transform2D, Vec2,
};
use bonedry_solve::{
    solve_fabrik_2d, solve_sdls_ik_2d, solve_two_bone_ik_2d, EffectorTarget2D, Fabrik2DConfig,
    JointDrive2D, Sdls2DConfig, TwoBone2DConfig, XpbdConfig2D, XpbdSolver2D,
};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::Arc;

#[test]
fn two_bone_ik_2d_exact_soft_and_stretch() {
    let root = Vec2::new(0.0, 0.0);
    let target = Vec2::new(0.6, 0.4);
    let sol_ccw = solve_two_bone_ik_2d(root, 0.5, 0.5, target, &TwoBone2DConfig { bend_dir: 1, ..Default::default() });
    let sol_cw = solve_two_bone_ik_2d(root, 0.5, 0.5, target, &TwoBone2DConfig { bend_dir: -1, ..Default::default() });

    assert!(sol_ccw.reachable);
    assert!(sol_ccw.end.distance(target) < 1e-6);
    assert!((root.distance(sol_ccw.mid) - 0.5).abs() < 1e-6);
    assert!((sol_ccw.mid.distance(sol_ccw.end) - 0.5).abs() < 1e-6);
    assert!((sol_ccw.mid - root).cross(target - root) < 0.0 || (target - root).cross(sol_ccw.mid - root) > 0.0);
    assert!(sol_ccw.mid.distance(sol_cw.mid) > 0.2, "CW and CCW bend solutions must be mirrored");

    // Soft IK smoothly compresses near full extension without popping
    let soft = solve_two_bone_ik_2d(
        root,
        0.5,
        0.5,
        Vec2::new(1.0, 0.0),
        &TwoBone2DConfig { bend_dir: 1, softness: 0.05, stretch: false, max_stretch: 1.0 },
    );
    assert!(soft.end.x < 1.0 && soft.end.x > 0.95);

    // Stretchy IK reaches beyond l1 + l2 cleanly
    let stretched = solve_two_bone_ik_2d(
        root,
        0.5,
        0.5,
        Vec2::new(1.2, 0.0),
        &TwoBone2DConfig { bend_dir: 1, softness: 0.0, stretch: true, max_stretch: 1.35 },
    );
    assert!((stretched.stretch_scale - 1.2).abs() < 1e-6);
    assert!(stretched.end.distance(Vec2::new(1.2, 0.0)) < 1e-4);
}

#[test]
fn fabrik_and_sdls_2d_reach_target_with_limits() {
    // FABRIK 4-segment chain
    let init = vec![
        Vec2::new(0.0, 0.0),
        Vec2::new(0.3, 0.0),
        Vec2::new(0.6, 0.0),
        Vec2::new(0.9, 0.0),
    ];
    let target = Vec2::new(0.45, 0.55);
    let res = solve_fabrik_2d(&init, target, &Fabrik2DConfig::default());
    assert!(res.reachable);
    assert!(res.final_error_m < 1e-4, "FABRIK error={}", res.final_error_m);

    // SDLS 3-DOF Revolute arm
    let mut rig = Rig2D::new("arm3");
    let b0 = rig.add_bone_world("base", None, Vec2::new(0.0, 0.0), Vec2::new(0.0, 0.1), 0, None);
    let b1 = rig.add_bone_world("l1", Some(b0), Vec2::new(0.0, 0.1), Vec2::new(0.4, 0.1), 0, None);
    let b2 = rig.add_bone_world("l2", Some(b1), Vec2::new(0.4, 0.1), Vec2::new(0.8, 0.1), 0, None);
    let b3 = rig.add_bone_world("l3", Some(b2), Vec2::new(0.8, 0.1), Vec2::new(1.1, 0.1), 0, None);

    let eff = EffectorTarget2D {
        link: b3,
        tip_local: Vec2::new(0.3, 0.0),
        target_world: Vec2::new(0.45, 0.65),
        weight: 1.0,
    };
    let sdls = solve_sdls_ik_2d(&rig, None, &HashMap::new(), &[eff], &Sdls2DConfig::default());
    assert!(sdls.final_error_m < 2e-3, "SDLS 2D error={}", sdls.final_error_m);
}

#[test]
fn xpbd_2d_four_bar_closed_loop_residual_is_sub_millimeter() {
    let parts = vec![
        PartInput2D {
            name: "ground".into(),
            mesh: Some(Arc::new(Mesh2D::make_rect("ground", 0.34, 0.04))),
            colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.17, 0.02) }],
            rest_world: Transform2D::from_pos(Vec2::new(0.12, 0.02)),
            z_order: 0,
            is_static: true,
            restitution: 0.1,
            friction: 0.5,
            density: None,
            tags: Vec::new(),
        },
        PartInput2D {
            name: "crank".into(),
            mesh: Some(Arc::new(Mesh2D::make_rect("crank", 0.024, 0.10))),
            colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.012, 0.05) }],
            rest_world: Transform2D::from_pos(Vec2::new(0.0, 0.09)),
            z_order: 1,
            is_static: false,
            restitution: 0.1,
            friction: 0.5,
            density: None,
            tags: Vec::new(),
        },
        PartInput2D {
            name: "coupler".into(),
            mesh: Some(Arc::new(Mesh2D::make_rect("coupler", 0.26, 0.022))),
            colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.13, 0.011) }],
            rest_world: Transform2D::from_pos_angle(Vec2::new(0.12, 0.19), 22.619865_f64.to_radians()),
            z_order: 2,
            is_static: false,
            restitution: 0.1,
            friction: 0.5,
            density: None,
            tags: Vec::new(),
        },
        PartInput2D {
            name: "rocker".into(),
            mesh: Some(Arc::new(Mesh2D::make_rect("rocker", 0.024, 0.20))),
            colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.012, 0.10) }],
            rest_world: Transform2D::from_pos(Vec2::new(0.24, 0.14)),
            z_order: 1,
            is_static: false,
            restitution: 0.1,
            friction: 0.5,
            density: None,
            tags: Vec::new(),
        },
    ];
    let mut rig = bind_rigid_2d("four_bar_2d", Some("ground"), &parts, 100.0, Vec2::ZERO, None, 100.0).unwrap();
    let g = rig.link_id("ground").unwrap();
    let c = rig.link_id("crank").unwrap();
    let co = rig.link_id("coupler").unwrap();
    let r = rig.link_id("rocker").unwrap();
    let j_crank = rig.add_joint_world("j_crank", g, c, JointKind2D::Revolute { range: None }, Vec2::new(0.0, 0.04), Vec2::X, 0.0);
    rig.add_joint_world("j_coupler", c, co, JointKind2D::Revolute { range: None }, Vec2::new(0.0, 0.14), Vec2::X, 0.0);
    rig.add_joint_world("j_rocker", g, r, JointKind2D::Revolute { range: None }, Vec2::new(0.24, 0.04), Vec2::X, 0.0);
    let pin_w = Vec2::new(0.24, 0.24);
    rig.equalities.push(EqualityConstraint2D::PinConnect {
        name: "close".into(),
        link_a: co,
        anchor_a: rig.links[co.0].rest_world.inverse().transform_point(pin_w),
        link_b: r,
        anchor_b: rig.links[r.0].rest_world.inverse().transform_point(pin_w),
        compliance: 0.0,
    });

    let mut solver = XpbdSolver2D::from_rig(
        &rig,
        XpbdConfig2D {
            substeps: 20,
            iterations_per_substep: 10,
            velocity_damping: 0.3,
            angular_damping: 0.3,
            gravity: Vec2::ZERO,
            enable_contacts: false,
            collision_margin: 0.0,
            contact_compliance: 0.0,
        },
    );

    let mut max_res = 0.0f64;
    let steps = 60;
    for k in 0..=steps {
        let ang = 2.0 * PI * (k as f64) / (steps as f64);
        let mut drives = HashMap::new();
        drives.insert(j_crank, JointDrive2D::Position { target: ang, compliance: 0.0 });
        let rep = solver.step(&rig, 1.0 / 30.0, &drives);
        max_res = max_res.max(rep.max_loop_residual_m);
    }
    assert!(max_res < 1e-4, "2D 4-bar closed-loop residual too large: {max_res}");
}

#[test]
fn xpbd_2d_free_fall_bounce_and_box_stacking() {
    // 1. Free-fall + bounce of a circle on ground_y = 0
    let ball = PartInput2D {
        name: "ball".into(),
        mesh: Some(Arc::new(Mesh2D::make_circle("ball", 0.1, 20))),
        colliders: vec![Shape2D::Circle { center: Vec2::ZERO, radius: 0.1 }],
        rest_world: Transform2D::from_pos(Vec2::new(0.0, 1.1)),
        z_order: 0,
        is_static: false,
        restitution: 0.8,
        friction: 0.3,
        density: Some(100.0),
        tags: Vec::new(),
    };
    let rig = bind_rigid_2d("ball_drop", None, &[ball], 100.0, Vec2::new(0.0, -9.81), Some(0.0), 100.0).unwrap();
    let mut solver = XpbdSolver2D::from_rig(
        &rig,
        XpbdConfig2D {
            substeps: 10,
            iterations_per_substep: 4,
            velocity_damping: 0.0,
            angular_damping: 0.0,
            gravity: Vec2::new(0.0, -9.81),
            enable_contacts: true,
            collision_margin: 0.0,
            contact_compliance: 0.0,
        },
    );

    // After t = 0.30s (still airborne: y = 1.1 - 0.5*9.81*0.09 = 0.65855)
    let empty = HashMap::new();
    for _ in 0..18 {
        solver.step(&rig, 1.0 / 60.0, &empty);
    }
    let y_air = solver.link_transforms()[0].pos.y;
    let y_analytic = 1.1 - 0.5 * 9.81 * 0.30 * 0.30;
    assert!((y_air - y_analytic).abs() < 0.03, "free-fall mismatch: got {y_air}, want {y_analytic}");

    // Run through impact and verify bounce rebound above 0.45 m
    let mut hit_ground = false;
    let mut peak_rebound = 0.0f64;
    for _ in 0..60 {
        let rep = solver.step(&rig, 1.0 / 60.0, &empty);
        let y = solver.link_transforms()[0].pos.y;
        assert!(y >= 0.08, "ball tunneled through ground: y={y}");
        if rep.active_contacts > 0 {
            hit_ground = true;
        }
        if hit_ground {
            peak_rebound = peak_rebound.max(y);
        }
    }
    assert!(hit_ground, "ball should contact ground");
    assert!(peak_rebound > 0.55, "elastic ball (e=0.8) should rebound, peak={peak_rebound}");

    // 2. Two stacked boxes resting stably on ground_y = 0 (tests 2-point SAT contact manifolds)
    let b0 = PartInput2D {
        name: "box0".into(),
        mesh: Some(Arc::new(Mesh2D::make_rect("box0", 0.4, 0.2))),
        colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.2, 0.1) }],
        rest_world: Transform2D::from_pos(Vec2::new(0.0, 0.105)),
        z_order: 0,
        is_static: false,
        restitution: 0.0,
        friction: 0.8,
        density: Some(100.0),
        tags: Vec::new(),
    };
    let b1 = PartInput2D {
        name: "box1".into(),
        mesh: Some(Arc::new(Mesh2D::make_rect("box1", 0.3, 0.2))),
        colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.15, 0.1) }],
        rest_world: Transform2D::from_pos(Vec2::new(0.0, 0.31)),
        z_order: 1,
        is_static: false,
        restitution: 0.0,
        friction: 0.8,
        density: Some(100.0),
        tags: Vec::new(),
    };
    let stack_rig = bind_rigid_2d("stack", None, &[b0, b1], 100.0, Vec2::new(0.0, -9.81), Some(0.0), 100.0).unwrap();
    let mut stack_solver = XpbdSolver2D::from_rig(&stack_rig, XpbdConfig2D::default());
    for _ in 0..90 {
        stack_solver.step(&stack_rig, 1.0 / 60.0, &empty);
    }
    let tfs = stack_solver.link_transforms();
    assert!((tfs[0].pos.y - 0.10).abs() < 0.015, "bottom box settled at y={}", tfs[0].pos.y);
    assert!((tfs[1].pos.y - 0.30).abs() < 0.02, "top box settled at y={}", tfs[1].pos.y);
    assert!(tfs[1].rot.angle().abs() < 0.05, "top box stayed upright, angle={}", tfs[1].rot.angle());
}

#[test]
fn xpbd_2d_motor_max_torque_clamps_acceleration() {
    let make_arm = || {
        let base = PartInput2D {
            name: "base".into(),
            mesh: None,
            colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.1, 0.05) }],
            rest_world: Transform2D::from_pos(Vec2::ZERO),
            z_order: 0,
            is_static: true,
            restitution: 0.0,
            friction: 0.5,
            density: Some(100.0),
            tags: Vec::new(),
        };
        let arm = PartInput2D {
            name: "arm".into(),
            mesh: None,
            colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.4, 0.05) }],
            rest_world: Transform2D::from_pos(Vec2::new(0.4, 0.0)),
            z_order: 1,
            is_static: false,
            restitution: 0.0,
            friction: 0.5,
            density: Some(100.0),
            tags: Vec::new(),
        };
        let mut rig = bind_rigid_2d("motor_test", Some("base"), &[base, arm], 100.0, Vec2::ZERO, None, 100.0).unwrap();
        let b = rig.link_id("base").unwrap();
        let a = rig.link_id("arm").unwrap();
        let j = rig.add_joint_world("j_arm", b, a, JointKind2D::Revolute { range: None }, Vec2::ZERO, Vec2::X, 0.0);
        (rig, j)
    };

    let (rig_weak, j_weak) = make_arm();
    let (rig_strong, j_strong) = make_arm();
    let cfg = XpbdConfig2D {
        substeps: 8,
        iterations_per_substep: 6,
        velocity_damping: 0.0,
        angular_damping: 0.0,
        gravity: Vec2::ZERO,
        enable_contacts: false,
        collision_margin: 0.0,
        contact_compliance: 0.0,
    };
    let mut s_weak = XpbdSolver2D::from_rig(&rig_weak, cfg.clone());
    let mut s_strong = XpbdSolver2D::from_rig(&rig_strong, cfg);

    let mut d_weak = HashMap::new();
    d_weak.insert(j_weak, JointDrive2D::Velocity { target_vel: 8.0, max_torque: 0.05 });
    let mut d_strong = HashMap::new();
    d_strong.insert(j_strong, JointDrive2D::Velocity { target_vel: 8.0, max_torque: 200.0 });

    for _ in 0..10 {
        s_weak.step(&rig_weak, 1.0 / 60.0, &d_weak);
        s_strong.step(&rig_strong, 1.0 / 60.0, &d_strong);
    }

    let ang_weak = s_weak.link_transforms()[1].rot.angle().abs();
    let ang_strong = s_strong.link_transforms()[1].rot.angle().abs();
    assert!(
        ang_strong > ang_weak * 5.0,
        "torque-clamped motor should rotate much less than strong motor: weak={ang_weak:.4}, strong={ang_strong:.4}"
    );
}

#[test]
fn xpbd_2d_edge_chain_ghost_vertex_smooth_slide() {
    let terrain = PartInput2D {
        name: "terrain".into(),
        mesh: None,
        colliders: vec![Shape2D::EdgeChain {
            points: vec![
                Vec2::new(-2.0, 0.0),
                Vec2::new(-0.5, 0.0),
                Vec2::new(0.0, 0.0),
                Vec2::new(0.5, 0.0),
                Vec2::new(2.0, 0.0),
            ],
            closed: false,
        }],
        rest_world: Transform2D::IDENTITY,
        z_order: 0,
        is_static: true,
        restitution: 0.0,
        friction: 0.0,
        density: Some(100.0),
        tags: Vec::new(),
    };
    let slider = PartInput2D {
        name: "slider".into(),
        mesh: None,
        colliders: vec![Shape2D::Circle { center: Vec2::ZERO, radius: 0.1 }],
        rest_world: Transform2D::from_pos(Vec2::new(-1.0, 0.102)),
        z_order: 1,
        is_static: false,
        restitution: 0.0,
        friction: 0.0,
        density: Some(100.0),
        tags: Vec::new(),
    };
    let rig = bind_rigid_2d("edge_slide", Some("terrain"), &[terrain, slider], 100.0, Vec2::new(0.0, -9.81), None, 100.0).unwrap();
    let mut solver = XpbdSolver2D::from_rig(
        &rig,
        XpbdConfig2D {
            substeps: 10,
            iterations_per_substep: 6,
            velocity_damping: 0.0,
            angular_damping: 0.0,
            gravity: Vec2::new(0.0, -9.81),
            enable_contacts: true,
            collision_margin: 0.0,
            contact_compliance: 0.0,
        },
    );
    let sid = rig.link_id("slider").unwrap();
    solver.apply_link_impulse(sid, Vec2::new(12.0, 0.0), 0.0);
    let empty = HashMap::new();
    let mut max_y = 0.0f64;
    for _ in 0..45 {
        solver.step(&rig, 1.0 / 60.0, &empty);
        max_y = max_y.max(solver.link_transforms()[sid.0].pos.y);
    }
    let end_x = solver.link_transforms()[sid.0].pos.x;
    assert!(end_x > 0.6, "slider should cross internal edge-chain vertices cleanly, end_x={end_x}");
    assert!(max_y < 0.125, "slider should not pop up over internal ghost vertices, max_y={max_y}");
}
