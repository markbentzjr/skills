use bonedry_bind::{bind_rigid_assembly, PartInput};
use bonedry_core::{Axis, EqualityConstraint, JointKind, PistonSpec, Quat, Transform, TriMesh, Vec3};
use bonedry_solve::{
    solve_sdls_ik, solve_two_bone_ik, EffectorTarget, JointDrive, SdlsConfig, SecondaryTask,
    XpbdConfig, XpbdSolver,
};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::Arc;

/// Analytic circle-circle intersection for 2D XZ planar 4-bar verification.
fn analytic_four_bar_pin_c(p_b: Vec3, l_coupler: f64, p_d: Vec3, l_rocker: f64) -> Vec3 {
    let dx = p_d.x - p_b.x;
    let dz = p_d.z - p_b.z;
    let d = (dx * dx + dz * dz).sqrt();
    let a = (l_coupler * l_coupler - l_rocker * l_rocker + d * d) / (2.0 * d);
    let h = (l_coupler * l_coupler - a * a).max(0.0).sqrt();
    let mx = p_b.x + a * dx / d;
    let mz = p_b.z + a * dz / d;
    // Upper (+Z) assembly branch
    let c1 = Vec3::new(mx - h * dz / d, 0.0, mz + h * dx / d);
    let c2 = Vec3::new(mx + h * dz / d, 0.0, mz - h * dx / d);
    if c1.z >= c2.z { c1 } else { c2 }
}

#[test]
fn closed_loop_four_bar_crank_rocker_residual_under_1e5() {
    // Grashof crank-rocker in XZ plane (rotation around +Y):
    // Ground A=(0,0,0), D=(0.40,0,0) (L0=0.40)
    // Crank AB: L1 = 0.12 (starts along +Z: B=(0,0,0.12))
    // Coupler BC: L2 = 0.36
    // Rocker DC: L3 = 0.28
    // Grashof: s + l = 0.12 + 0.40 = 0.52 <= p + q = 0.36 + 0.28 = 0.64 (full crank rotation!)
    let a = Vec3::new(0.0, 0.0, 0.0);
    let d = Vec3::new(0.40, 0.0, 0.0);
    let l1 = 0.12;
    let l2 = 0.36;
    let l3 = 0.28;
    let b0 = Vec3::new(0.0, 0.0, l1);
    let c0 = analytic_four_bar_pin_c(b0, l2, d, l3);

    let make_bar = |name: &str, p0: Vec3, p1: Vec3| -> PartInput {
        let len = (p1 - p0).length();
        let mid = (p0 + p1) * 0.5;
        let dir = (p1 - p0) / len;
        let rot = Quat::from_rotation_arc(Vec3::X, dir);
        PartInput {
            name: name.into(),
            mesh: Arc::new(TriMesh::make_box(name, len, 0.025, 0.025)),
            rest_world: Transform::from_pos_rot(mid, rot),
            tags: Vec::new(),
        }
    };

    let parts = vec![
        PartInput {
            name: "ground".into(),
            mesh: Arc::new(TriMesh::make_box("ground", 0.50, 0.06, 0.04)),
            rest_world: Transform::from_pos(Vec3::new(0.20, 0.0, -0.02)),
            tags: Vec::new(),
        },
        make_bar("crank", a, b0),
        make_bar("coupler", b0, c0),
        make_bar("rocker", d, c0),
    ];

    let mut rig = bind_rigid_assembly("four_bar", &parts, Some("ground"), 2700.0).unwrap();
    let g = rig.link_id("ground").unwrap();
    let cr = rig.link_id("crank").unwrap();
    let co = rig.link_id("coupler").unwrap();
    let ro = rig.link_id("rocker").unwrap();

    let j_crank = rig.add_joint_world("j_crank", g, cr, JointKind::Hinge { axis: Vec3::Y, range: None }, a, Vec3::Y, 0.2);
    rig.add_joint_world("j_b", cr, co, JointKind::Hinge { axis: Vec3::Y, range: None }, b0, Vec3::Y, 0.1);
    rig.add_joint_world("j_d", g, ro, JointKind::Hinge { axis: Vec3::Y, range: None }, d, Vec3::Y, 0.1);
    // Closed loop pin C!
    rig.add_joint_world("j_c_loop", co, ro, JointKind::Hinge { axis: Vec3::Y, range: None }, c0, Vec3::Y, 0.1);

    let cfg = XpbdConfig {
        substeps: 30,
        iterations_per_substep: 10,
        velocity_damping: 0.45,
        gravity: Vec3::ZERO,
        ..XpbdConfig::default()
    };
    let mut solver = XpbdSolver::from_rig(&rig, cfg);

    let frames = 60;
    let dt = 1.0 / 60.0;
    let mut worst_residual = 0.0f64;
    let mut worst_analytic_err = 0.0f64;

    for f in 0..=frames {
        let theta = 2.0 * PI * (f as f64) / (frames as f64);
        let mut drives = HashMap::new();
        drives.insert(j_crank, JointDrive::Position { target: theta, compliance: 0.0 });
        let rep = solver.step(&rig, dt, &drives);
        worst_residual = worst_residual.max(rep.max_loop_residual_m);

        // Compare solved pin C world position against exact analytic circle-circle intersection
        let poses = solver.link_world_transforms();
        let b_solved = poses[cr.0].transform_point(Vec3::new(0.5 * l1, 0.0, 0.0));
        let c_solved = poses[ro.0].transform_point(Vec3::new(0.5 * l3, 0.0, 0.0));
        let c_exact = analytic_four_bar_pin_c(b_solved, l2, d, l3);
        worst_analytic_err = worst_analytic_err.max((c_solved - c_exact).length());
    }

    assert!(
        worst_residual < 1e-5,
        "4-bar closed-loop pin residual too high: {worst_residual:.3e} m"
    );
    assert!(
        worst_analytic_err < 1e-3,
        "4-bar pin C deviated from analytic solution: {worst_analytic_err:.3e} m"
    );
}

#[test]
fn gear_ratio_phase_lock_over_three_revolutions() {
    let parts = vec![
        PartInput {
            name: "frame".into(),
            mesh: Arc::new(TriMesh::make_box("frame", 0.4, 0.2, 0.04)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, -0.04)),
            tags: Vec::new(),
        },
        PartInput {
            name: "gear1".into(),
            mesh: Arc::new(TriMesh::make_gear("gear1", 24, 0.006, 0.02)),
            rest_world: Transform::from_pos(Vec3::new(-0.054, 0.0, 0.0)),
            tags: Vec::new(),
        },
        PartInput {
            name: "gear2".into(),
            mesh: Arc::new(TriMesh::make_gear("gear2", 12, 0.006, 0.02)),
            rest_world: Transform::from_pos(Vec3::new(0.054, 0.0, 0.0)),
            tags: Vec::new(),
        },
    ];
    let mut rig = bind_rigid_assembly("gearbox", &parts, Some("frame"), 7850.0).unwrap();
    let f = rig.link_id("frame").unwrap();
    let g1 = rig.link_id("gear1").unwrap();
    let g2 = rig.link_id("gear2").unwrap();

    let j1 = rig.add_joint_world("j1", f, g1, JointKind::Hinge { axis: Vec3::Z, range: None }, Vec3::new(-0.054, 0.0, 0.0), Vec3::Z, 0.05);
    let j2 = rig.add_joint_world("j2", f, g2, JointKind::Hinge { axis: Vec3::Z, range: None }, Vec3::new(0.054, 0.0, 0.0), Vec3::Z, 0.05);

    let ratio = -2.0; // 24-tooth driving 12-tooth
    rig.equalities.push(EqualityConstraint::GearCouple {
        name: "mesh_2to1".into(),
        master_joint: j1,
        slave_joint: j2,
        ratio,
        phase_offset: 0.0,
        compliance: 0.0,
    });

    let mut solver = XpbdSolver::from_rig(
        &rig,
        XpbdConfig {
            substeps: 24,
            iterations_per_substep: 8,
            velocity_damping: 0.3,
            gravity: Vec3::ZERO,
            ..XpbdConfig::default()
        },
    );

    let steps = 180;
    let total_angle = 6.0 * PI; // 3 full revolutions (1080 deg)
    let mut max_phase_err = 0.0f64;

    for s in 1..=steps {
        let target = total_angle * (s as f64) / (steps as f64);
        let mut drives = HashMap::new();
        drives.insert(j1, JointDrive::Position { target, compliance: 0.0 });
        solver.step(&rig, 1.0 / 60.0, &drives);

        let th1 = solver.joint_angle(j1);
        let th2 = solver.joint_angle(j2);
        let phase_err = (th2 - ratio * th1).abs();
        max_phase_err = max_phase_err.max(phase_err);
    }

    assert!(
        max_phase_err < 1e-4,
        "gear phase lock error over 3 revolutions too high: {max_phase_err:.3e} rad"
    );
}

#[test]
fn hydraulic_piston_coaxial_and_stroke_bounds() {
    let parts = vec![
        PartInput {
            name: "base".into(),
            mesh: Arc::new(TriMesh::make_box("base", 0.3, 0.1, 0.06)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.0)),
            tags: Vec::new(),
        },
        PartInput {
            name: "boom".into(),
            mesh: Arc::new(TriMesh::make_box("boom", 0.4, 0.04, 0.04)),
            rest_world: Transform::from_pos(Vec3::new(0.2, 0.0, 0.10)),
            tags: Vec::new(),
        },
        PartInput {
            name: "p_cyl".into(),
            mesh: Arc::new(TriMesh::make_cylinder("p_cyl", 0.015, 0.12, 16, Axis::Z)),
            rest_world: Transform::from_pos(Vec3::new(0.15, 0.0, 0.05)),
            tags: Vec::new(),
        },
        PartInput {
            name: "p_rod".into(),
            mesh: Arc::new(TriMesh::make_cylinder("p_rod", 0.010, 0.12, 16, Axis::Z)),
            rest_world: Transform::from_pos(Vec3::new(0.18, 0.0, 0.08)),
            tags: Vec::new(),
        },
    ];
    let mut rig = bind_rigid_assembly("boom_rig", &parts, Some("base"), 2700.0).unwrap();
    let b = rig.link_id("base").unwrap();
    let bm = rig.link_id("boom").unwrap();
    let pc = rig.link_id("p_cyl").unwrap();
    let pr = rig.link_id("p_rod").unwrap();

    let j_boom = rig.add_joint_world(
        "j_boom",
        b,
        bm,
        JointKind::Hinge { axis: Vec3::Y, range: Some((-0.8, 0.8)) },
        Vec3::new(0.0, 0.0, 0.10),
        Vec3::Y,
        0.2,
    );
    rig.pistons.push(PistonSpec {
        name: "lift_piston".into(),
        base_link: b,
        base_anchor: Vec3::new(0.12, 0.0, 0.02),
        target_link: bm,
        target_anchor: Vec3::new(0.05, 0.0, 0.0),
        cylinder_link: pc,
        rod_link: pr,
        stroke_range: (0.08, 0.35),
        compliance: 0.0,
    });

    let mut solver = XpbdSolver::from_rig(&rig, XpbdConfig::default());
    let mut drives = HashMap::new();
    drives.insert(j_boom, JointDrive::Position { target: -0.45, compliance: 0.0 });
    let rep = solver.step(&rig, 1.0 / 60.0, &drives);
    let stroke = rep.piston_strokes[0].1;
    assert!(stroke >= 0.079 && stroke <= 0.351);

    let poses = solver.link_world_transforms();
    let cyl_axis = poses[pc.0].transform_dir(Vec3::Z).normalize_or_zero();
    let rod_axis = poses[pr.0].transform_dir(Vec3::Z).normalize_or_zero();
    assert!(cyl_axis.dot(rod_axis) > 0.999999);
}

#[test]
fn analytic_two_bone_and_sdls_nullspace_ik() {
    // 1. Analytic 2-Bone IK
    let root = Vec3::new(0.0, 0.0, 0.0);
    let target = Vec3::new(0.45, 0.0, 0.35);
    let pole = Vec3::new(0.0, 0.0, 1.0);
    let tb = solve_two_bone_ik(root, 0.4, 0.35, target, pole);
    assert!(tb.reachable);
    assert!((tb.end - target).length() < 1e-9);
    assert!(((tb.mid - root).length() - 0.4).abs() < 1e-9);
    assert!(((tb.end - tb.mid).length() - 0.35).abs() < 1e-9);

    // 2. 4-DOF Redundant Planar Arm for SDLS + Null-Space Stacking
    let parts = vec![
        PartInput {
            name: "base".into(),
            mesh: Arc::new(TriMesh::make_box("base", 0.1, 0.1, 0.05)),
            rest_world: Transform::from_pos(Vec3::ZERO),
            tags: Vec::new(),
        },
        PartInput {
            name: "l1".into(),
            mesh: Arc::new(TriMesh::make_box("l1", 0.3, 0.04, 0.04)),
            rest_world: Transform::from_pos(Vec3::new(0.15, 0.0, 0.0)),
            tags: Vec::new(),
        },
        PartInput {
            name: "l2".into(),
            mesh: Arc::new(TriMesh::make_box("l2", 0.3, 0.04, 0.04)),
            rest_world: Transform::from_pos(Vec3::new(0.45, 0.0, 0.0)),
            tags: Vec::new(),
        },
        PartInput {
            name: "l3".into(),
            mesh: Arc::new(TriMesh::make_box("l3", 0.3, 0.04, 0.04)),
            rest_world: Transform::from_pos(Vec3::new(0.75, 0.0, 0.0)),
            tags: Vec::new(),
        },
        PartInput {
            name: "l4".into(),
            mesh: Arc::new(TriMesh::make_box("l4", 0.2, 0.03, 0.03)),
            rest_world: Transform::from_pos(Vec3::new(1.00, 0.0, 0.0)),
            tags: Vec::new(),
        },
    ];
    let mut rig = bind_rigid_assembly("arm_4dof", &parts, Some("base"), 2700.0).unwrap();
    let b = rig.link_id("base").unwrap();
    let l1 = rig.link_id("l1").unwrap();
    let l2 = rig.link_id("l2").unwrap();
    let l3 = rig.link_id("l3").unwrap();
    let l4 = rig.link_id("l4").unwrap();
    rig.add_joint_world("j1", b, l1, JointKind::Hinge { axis: Vec3::Y, range: Some((-2.2, 2.2)) }, Vec3::new(0.0, 0.0, 0.0), Vec3::Y, 0.1);
    rig.add_joint_world("j2", l1, l2, JointKind::Hinge { axis: Vec3::Y, range: Some((-2.2, 2.2)) }, Vec3::new(0.3, 0.0, 0.0), Vec3::Y, 0.1);
    rig.add_joint_world("j3", l2, l3, JointKind::Hinge { axis: Vec3::Y, range: Some((-2.2, 2.2)) }, Vec3::new(0.6, 0.0, 0.0), Vec3::Y, 0.1);
    rig.add_joint_world("j4", l3, l4, JointKind::Hinge { axis: Vec3::Y, range: Some((-2.2, 2.2)) }, Vec3::new(0.9, 0.0, 0.0), Vec3::Y, 0.1);

    // (a) Reachable target with secondary rest-posture null-space task
    let targets = vec![EffectorTarget {
        link_id: l4,
        local_tip: Vec3::new(0.1, 0.0, 0.0),
        target_world: Vec3::new(0.65, 0.0, 0.45),
        weight: 1.0,
    }];
    let sec = SecondaryTask { rest_angles: vec![0.0; 4], gain: 0.25 };
    let res = solve_sdls_ik(&rig, &[0.2, 0.2, 0.2, 0.2], &targets, Some(&sec), &SdlsConfig::default());
    assert!(res.final_error_m < 1e-4, "SDLS error too high: {}", res.final_error_m);
    assert!(res.joint_values.iter().all(|v| v.is_finite()));

    // (b) Out-of-reach singularity stability (must never blow up or produce NaN)
    let far_target = vec![EffectorTarget {
        link_id: l4,
        local_tip: Vec3::new(0.1, 0.0, 0.0),
        target_world: Vec3::new(5.0, 0.0, 0.0),
        weight: 1.0,
    }];
    let res_far = solve_sdls_ik(&rig, &[0.0; 4], &far_target, None, &SdlsConfig::default());
    assert!(res_far.joint_values.iter().all(|v| v.is_finite()));
    let tip = res_far.link_transforms[l4.0].transform_point(Vec3::new(0.1, 0.0, 0.0));
    assert!((tip.x - 1.1).abs() < 1e-2);
}
