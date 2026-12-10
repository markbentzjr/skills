use bonedry_bind::{bind_rigid_assembly, PartInput};
use bonedry_core::{Axis, JointKind, Quat, Transform, TriMesh, Vec3};
use bonedry_lint::{lint_rig_and_clip, LintConfig};
use bonedry_motion::{
    generate_actuate, generate_turntable, spring_decay_quat, spring_decay_vec3, ActuateTarget,
    EaseMode,
};
use bonedry_solve::XpbdConfig;
use std::sync::Arc;

#[test]
fn holden_springs_timestep_independent_r3_and_so3() {
    let halflife = 0.12;
    let total_t = 0.5;

    // R^3: 120 small steps vs 1 single step of dt = 0.5
    let x0 = Vec3::new(1.5, -0.8, 2.2);
    let v0 = Vec3::new(-0.3, 1.1, 0.4);
    let (x_big, v_big) = spring_decay_vec3(x0, v0, halflife, total_t);

    let mut x_small = x0;
    let mut v_small = v0;
    let dt = total_t / 120.0;
    for _ in 0..120 {
        let (xn, vn) = spring_decay_vec3(x_small, v_small, halflife, dt);
        x_small = xn;
        v_small = vn;
    }
    assert!((x_big - x_small).length() < 1e-11);
    assert!((v_big - v_small).length() < 1e-11);

    // SO(3): 120 small steps vs 1 single step of dt = 0.5
    let q0 = Quat::from_axis_angle(Vec3::new(0.2, 0.9, -0.4), 1.4);
    let w0 = Vec3::new(-0.5, 0.3, 0.7);
    let (q_big, w_big) = spring_decay_quat(q0, w0, halflife, total_t);

    let mut q_small = q0;
    let mut w_small = w0;
    for _ in 0..120 {
        let (qn, wn) = spring_decay_quat(q_small, w_small, halflife, dt);
        q_small = qn;
        w_small = wn;
    }
    assert!(q_big.angle_between(q_small) < 1e-10);
    assert!((w_big - w_small).length() < 1e-10);
}

#[test]
fn turntable_and_cyclic_actuate_pass_lint_clean() {
    let parts = vec![
        PartInput {
            name: "base".into(),
            mesh: Arc::new(TriMesh::make_box("base", 0.25, 0.25, 0.06)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.03)),
            tags: Vec::new(),
        },
        PartInput {
            name: "arm".into(),
            mesh: Arc::new(TriMesh::make_box("arm", 0.05, 0.05, 0.30)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.25)),
            tags: Vec::new(),
        },
    ];
    let mut rig = bind_rigid_assembly("clean_arm", &parts, Some("base"), 2700.0).unwrap();
    let b = rig.link_id("base").unwrap();
    let a = rig.link_id("arm").unwrap();
    let j = rig.add_joint_world(
        "shoulder",
        b,
        a,
        JointKind::Hinge { axis: Vec3::Y, range: Some((-1.5, 1.5)) },
        Vec3::new(0.0, 0.0, 0.10),
        Vec3::Y,
        0.2,
    );

    let tt = generate_turntable(&rig, "spin", 2.0, 60.0, 1.0, Axis::Z);
    let rep_tt = lint_rig_and_clip(&rig, Some(&tt), &LintConfig::default(), &[]);
    assert!(rep_tt.is_clean(), "turntable lint not clean: {}", rep_tt.format_compact());
    assert!(rep_tt.format_compact().is_empty());

    let act = generate_actuate(
        &rig,
        "wave",
        2.0,
        60.0,
        true,
        &[ActuateTarget {
            joint_id: j,
            from: -0.5,
            to: 0.5,
            ease: EaseMode::Cubic,
            cyclic: true,
            continuous: false,
        }],
        XpbdConfig::default(),
    );
    let rep_act = lint_rig_and_clip(&rig, Some(&act), &LintConfig::default(), &[]);
    assert!(rep_act.is_clean(), "cyclic actuate lint not clean: {}", rep_act.format_compact());
}
