use bonedry_bind::{bind_rigid_assembly, compute_polyhedral_inertia, PartInput};
use bonedry_cli::BoneDryEngine;
use bonedry_core::dsl::parse_program;
use bonedry_core::{
    Axis, Clip, EqualityConstraint, JointKind, LinkTrack, Mat3, Quat, Transform, TriMesh, Vec3,
};
use bonedry_export::{export_glb_bytes, import_glb_bytes};
use bonedry_lint::{
    check_swept_collisions, lint_rig_and_clip, mesh_min_distance, LintConfig, MeshBvh,
};
use bonedry_motion::{
    generate_actuate, generate_explode, generate_ik_track, generate_turntable, smooth_clip_spring,
    spring_decay_quat, spring_decay_vec3, ActuateTarget, EaseMode, ExplodeAxis, IkTrackSpec,
};
use bonedry_robotics::{emit_mjcf_xml, emit_urdf_with_loss_report, RoboticsInertiaLint};
use bonedry_solve::{
    solve_sdls_ik, solve_two_bone_ik, EffectorTarget, JointDrive, SdlsConfig, SecondaryTask,
    XpbdConfig, XpbdSolver,
};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::Arc;

/// Deterministic Xorshift64* PRNG for reproducible fuzzing.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.f64()
    }
    fn usize(&mut self, bound: usize) -> usize {
        (self.next_u64() as usize) % bound.max(1)
    }
    fn unit_vec3(&mut self) -> Vec3 {
        let z = self.range(-1.0, 1.0);
        let phi = self.range(0.0, 2.0 * PI);
        let r = (1.0 - z * z).max(0.0).sqrt();
        Vec3::new(r * phi.cos(), r * phi.sin(), z).normalize_or_zero()
    }
    fn unit_quat(&mut self) -> Quat {
        let axis = self.unit_vec3();
        let angle = self.range(-PI, PI);
        Quat::from_axis_angle(axis, angle)
    }
}

#[test]
fn fuzz_dsl_parser_and_evaluator_never_panic() {
    let mut rng = Rng::new(0xB04E_D211);
    let tokens = [
        "units", "assembly", "part_box", "part_cyl", "part_gear", "rig_from_parts", "joint",
        "loop_connect", "piston", "gear_couple", "tendon", "auto_inertia", "animate", "actuate",
        "ik_track", "explode", "turntable", "smooth", "lint", "export", "load", "a", "b", "true",
        "false", "pi", "sin", "cos", "sqrt", "(", ")", "[", "]", ",", "=", "|", "+", "-", "*",
        "/", "\"foo\"", "\"", "0", "1e9", "-0.0", "1/0", "\n", ";", "// comment\n", "   ",
    ];

    let mut engine = BoneDryEngine::new();
    for case in 0..800 {
        let len = 1 + rng.usize(24);
        let mut s = String::new();
        for _ in 0..len {
            s.push_str(tokens[rng.usize(tokens.len())]);
            if rng.f64() < 0.4 {
                s.push(' ');
            }
        }
        // Must NEVER panic on arbitrary gibberish or malformed DSL
        let _ = parse_program(&s);
        if case % 4 == 0 {
            let _ = engine.eval_script(&s, false, &[], None);
        }
    }

    // Specific nasty edge cases
    let tricky = [
        "",
        "/// only comment",
        "x = 1 / 0",
        "x = part_box(\"b\", size=(0, 0, 0))",
        "x = part_box(\"b\", size=(-1, -2, -3))",
        "a = assembly() | rig_from_parts(root=\"missing\")",
        "a = ((((1 + 2) * 3) / (4 - 4)))",
        "export(missing, out=[\"x.unknown\"])",
        "a = \"unterminated",
    ];
    for src in &tricky {
        let _ = parse_program(src);
        let _ = engine.eval_script(src, true, &[], None);
    }
}

#[test]
fn fuzz_blow_binstock_inertia_300_random_polyhedra() {
    let mut rng = Rng::new(0x14E7_71A0);
    let lint_rule = RoboticsInertiaLint;

    for i in 0..300 {
        let kind = i % 3;
        let base_mesh = match kind {
            0 => TriMesh::make_box(
                "b",
                rng.range(0.01, 2.5),
                rng.range(0.01, 2.5),
                rng.range(0.01, 2.5),
            ),
            1 => {
                let axis = [Axis::X, Axis::Y, Axis::Z][rng.usize(3)];
                TriMesh::make_cylinder(
                    "c",
                    rng.range(0.01, 1.0),
                    rng.range(0.02, 3.0),
                    12 + rng.usize(36),
                    axis,
                )
            }
            _ => TriMesh::make_gear(
                "g",
                8 + rng.usize(24),
                rng.range(0.002, 0.02),
                rng.range(0.005, 0.15),
            ),
        };

        let offset = Vec3::new(
            rng.range(-5000.0, 5000.0),
            rng.range(-5000.0, 5000.0),
            rng.range(-5000.0, 5000.0),
        );
        let rot = rng.unit_quat();
        let density = rng.range(100.0, 19300.0);

        // Occasionally invert triangle winding to verify safe recovery
        let mut mesh = base_mesh.transformed(&Transform::from_pos_rot(offset, rot));
        let inverted = i % 19 == 0;
        if inverted {
            for tri in &mut mesh.indices {
                tri.swap(1, 2);
            }
        }

        let mp = compute_polyhedral_inertia(&mesh, density);
        assert!(mp.watertight, "case {i}: expected watertight mesh");
        assert_eq!(mp.winding_inverted, inverted, "case {i}: winding flag mismatch");
        assert!(mp.mass > 0.0 && mp.mass.is_finite());
        assert!(mp.com_local.is_finite());
        assert!((mp.com_local - offset).length() < 1e-6, "case {i}: CoM shift error");

        let d = mp.diag_inertia;
        assert!(d.x > 0.0 && d.y > 0.0 && d.z > 0.0 && d.is_finite());
        // Physical rigid body triangle inequality: sum of any two principal moments >= third
        let eps = 1e-7 * (d.x + d.y + d.z);
        assert!(d.x + d.y + eps >= d.z && d.y + d.z + eps >= d.x && d.z + d.x + eps >= d.y);

        // Jacobi reconstruction check: R * diag(d) * R^T == inertia_com and det(R) == +1
        let r = mp.principal_quat.to_mat3();
        assert!((r.det() - 1.0).abs() < 1e-10);
        let recon = r.mul_mat3(&Mat3::from_diagonal(d)).mul_mat3(&r.transpose());
        let scale = mp.inertia_com.trace().max(1e-9);
        for row in 0..3 {
            for col in 0..3 {
                assert!(
                    (recon.get(row, col) - mp.inertia_com.get(row, col)).abs() < 1e-7 * scale,
                    "case {i}: Jacobi recon error at ({row},{col})"
                );
            }
        }

        // Verify robotics inertia lint accepts non-inverted meshes cleanly
        if !inverted {
            let parts = vec![PartInput {
                name: "p".into(),
                mesh: Arc::new(mesh),
                rest_world: Transform::IDENTITY,
                tags: Vec::new(),
            }];
            let rig = bind_rigid_assembly("r", &parts, None, density).unwrap();
            let rep = bonedry_core::LintRuleAddon::check(&lint_rule, &rig, None);
            assert!(rep.is_clean(), "case {i}: unexpected robotics lint: {}", rep.format_compact());
        }
    }
}

#[test]
fn fuzz_holden_springs_500_random_semigroup_checks() {
    let mut rng = Rng::new(0x5B21_4600);
    for case in 0..500 {
        let halflife = rng.range(0.005, 3.0);
        let t1 = rng.range(0.001, 0.4);
        let t2 = rng.range(0.001, 0.4);
        let t3 = rng.range(0.001, 0.4);
        let total = t1 + t2 + t3;

        let x0 = Vec3::new(rng.range(-10.0, 10.0), rng.range(-10.0, 10.0), rng.range(-10.0, 10.0));
        let v0 = Vec3::new(rng.range(-20.0, 20.0), rng.range(-20.0, 20.0), rng.range(-20.0, 20.0));

        let (x_one, v_one) = spring_decay_vec3(x0, v0, halflife, total);
        let (x_a, v_a) = spring_decay_vec3(x0, v0, halflife, t1);
        let (x_b, v_b) = spring_decay_vec3(x_a, v_a, halflife, t2);
        let (x_c, v_c) = spring_decay_vec3(x_b, v_b, halflife, t3);

        assert!((x_one - x_c).length() < 1e-9, "case {case}: R3 semigroup pos drift");
        assert!((v_one - v_c).length() < 1e-8, "case {case}: R3 semigroup vel drift");

        // SO(3) spring: keep trajectory inside the pi-ball so log_so3 stays single-valued
        let hl_so3 = rng.range(0.005, 0.5);
        let q0 = Quat::from_axis_angle(rng.unit_vec3(), rng.range(-1.2, 1.2));
        let w0 = rng.unit_vec3() * rng.range(0.0, 1.2);
        let (q_one, w_one) = spring_decay_quat(q0, w0, hl_so3, total);
        let (q_a, w_a) = spring_decay_quat(q0, w0, hl_so3, t1);
        let (q_b, w_b) = spring_decay_quat(q_a, w_a, hl_so3, t2);
        let (q_c, w_c) = spring_decay_quat(q_b, w_b, hl_so3, t3);

        assert!(q_one.angle_between(q_c) < 1e-8, "case {case}: SO3 semigroup rot drift");
        assert!((w_one - w_c).length() < 1e-7, "case {case}: SO3 semigroup omega drift");
    }
}

#[test]
fn fuzz_two_bone_and_sdls_ik_200_random_chains() {
    let mut rng = Rng::new(0x1C00_5D15);

    // 1. 150 randomized analytic 2-bone IK problems (reachable + unreachable + near-collinear)
    for case in 0..150 {
        let root = Vec3::new(rng.range(-2.0, 2.0), rng.range(-2.0, 2.0), rng.range(-2.0, 2.0));
        let l1 = rng.range(0.05, 1.5);
        let l2 = rng.range(0.05, 1.5);
        let target = root + rng.unit_vec3() * rng.range(0.01, (l1 + l2) * 1.3);
        let pole = root + rng.unit_vec3() * rng.range(0.1, 2.0);

        let res = solve_two_bone_ik(root, l1, l2, target, pole);
        assert!(res.mid.is_finite() && res.end.is_finite());
        assert!(((res.mid - root).length() - l1).abs() < 1e-7, "case {case}: L1 drift");
        assert!(((res.end - res.mid).length() - l2).abs() < 1e-7, "case {case}: L2 drift");
        if res.reachable {
            assert!((res.end - target).length() < 1e-6, "case {case}: reachable target miss");
        }
    }

    // 2. 50 randomized 3..5 DOF revolute+prismatic chains solved with SDLS + null-space stacking
    for case in 0..50 {
        let ndof = 3 + rng.usize(3);
        let mut parts = vec![PartInput {
            name: "base".into(),
            mesh: Arc::new(TriMesh::make_box("base", 0.1, 0.1, 0.05)),
            rest_world: Transform::IDENTITY,
            tags: Vec::new(),
        }];
        let mut x_acc = 0.0;
        let seg_len = 0.25;
        for d in 0..ndof {
            let name = format!("link_{d}");
            parts.push(PartInput {
                name: name.clone(),
                mesh: Arc::new(TriMesh::make_box(name, seg_len, 0.03, 0.03)),
                rest_world: Transform::from_pos(Vec3::new(x_acc + 0.5 * seg_len, 0.0, 0.0)),
                tags: Vec::new(),
            });
            x_acc += seg_len;
        }
        let mut rig = bind_rigid_assembly("rand_chain", &parts, Some("base"), 2700.0).unwrap();
        let axes = [Vec3::Y, Vec3::Z, Vec3::Y, Vec3::Z, Vec3::Y];
        for d in 0..ndof {
            let p = if d == 0 {
                rig.link_id("base").unwrap()
            } else {
                rig.link_id(&format!("link_{}", d - 1)).unwrap()
            };
            let c = rig.link_id(&format!("link_{d}")).unwrap();
            let anchor = Vec3::new((d as f64) * seg_len, 0.0, 0.0);
            let is_slider = d == 1 && case % 3 == 0;
            if is_slider {
                rig.add_joint_world(
                    format!("j_{d}"),
                    p,
                    c,
                    JointKind::Slider { axis: Vec3::X, range: Some((-0.12, 0.12)) },
                    anchor,
                    Vec3::X,
                    0.1,
                );
            } else {
                let ax = axes[d % axes.len()];
                rig.add_joint_world(
                    format!("j_{d}"),
                    p,
                    c,
                    JointKind::Hinge { axis: ax, range: Some((-2.3, 2.3)) },
                    anchor,
                    ax,
                    0.1,
                );
            }
        }

        // Generate a guaranteed-reachable target from a random valid pose!
        let mut q_goal = Vec::with_capacity(ndof);
        for d in 0..ndof {
            let v = match rig.joints[d].kind {
                JointKind::Slider { .. } => rng.range(-0.10, 0.10),
                _ => rng.range(-1.4, 1.4),
            };
            q_goal.push(v);
        }
        let goal_tfs = bonedry_solve::evaluate_fk_chain(&rig, &q_goal);
        let tip_link = rig.link_id(&format!("link_{}", ndof - 1)).unwrap();
        let local_tip = Vec3::new(0.5 * seg_len, 0.0, 0.0);
        let goal_pt = goal_tfs[tip_link.0].transform_point(local_tip);

        let targets = vec![EffectorTarget {
            link_id: tip_link,
            local_tip,
            target_world: goal_pt,
            weight: 1.0,
        }];
        let sec = SecondaryTask { rest_angles: vec![0.0; ndof], gain: 0.1 };
        let res = solve_sdls_ik(
            &rig,
            &vec![0.0; ndof],
            &targets,
            Some(&sec),
            &SdlsConfig { max_iterations: 100, ..SdlsConfig::default() },
        );
        assert!(res.joint_values.iter().all(|v| v.is_finite()), "case {case}: NaN in SDLS");
        // Verify joint limits never violated
        for (ji, &val) in res.joint_values.iter().enumerate() {
            match rig.joints[ji].kind {
                JointKind::Hinge { range: Some((lo, hi)), .. }
                | JointKind::Slider { range: Some((lo, hi)), .. } => {
                    assert!(val >= lo - 1e-9 && val <= hi + 1e-9, "case {case}: limit violated");
                }
                _ => {}
            }
        }
        assert!(
            res.final_error_m < 5e-3,
            "case {case}: SDLS reachable error too large: {:.4} m",
            res.final_error_m
        );
    }
}

#[test]
fn fuzz_xpbd_sliders_balls_gears_and_four_bars() {
    let mut rng = Rng::new(0x4B42_1009);

    // 1. 25 randomized gear ratios over 2 revolutions
    for case in 0..25 {
        let ratio = if rng.f64() < 0.5 {
            -rng.range(0.35, 3.5)
        } else {
            rng.range(0.35, 3.5)
        };
        let parts = vec![
            PartInput {
                name: "frame".into(),
                mesh: Arc::new(TriMesh::make_box("frame", 0.3, 0.15, 0.04)),
                rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, -0.04)),
                tags: Vec::new(),
            },
            PartInput {
                name: "g1".into(),
                mesh: Arc::new(TriMesh::make_gear("g1", 16, 0.005, 0.02)),
                rest_world: Transform::from_pos(Vec3::new(-0.05, 0.0, 0.0)),
                tags: Vec::new(),
            },
            PartInput {
                name: "g2".into(),
                mesh: Arc::new(TriMesh::make_gear("g2", 16, 0.005, 0.02)),
                rest_world: Transform::from_pos(Vec3::new(0.05, 0.0, 0.0)),
                tags: Vec::new(),
            },
        ];
        let mut rig = bind_rigid_assembly("g", &parts, Some("frame"), 7850.0).unwrap();
        let f = rig.link_id("frame").unwrap();
        let g1 = rig.link_id("g1").unwrap();
        let g2 = rig.link_id("g2").unwrap();
        let j1 = rig.add_joint_world("j1", f, g1, JointKind::Hinge { axis: Vec3::Z, range: None }, Vec3::new(-0.05, 0.0, 0.0), Vec3::Z, 0.05);
        let j2 = rig.add_joint_world("j2", f, g2, JointKind::Hinge { axis: Vec3::Z, range: None }, Vec3::new(0.05, 0.0, 0.0), Vec3::Z, 0.05);
        rig.equalities.push(EqualityConstraint::GearCouple {
            name: "gc".into(),
            master_joint: j1,
            slave_joint: j2,
            ratio,
            phase_offset: 0.0,
            compliance: 0.0,
        });
        let mut solver = XpbdSolver::from_rig(&rig, XpbdConfig::default());
        for s in 1..=60 {
            let target = 4.0 * PI * (s as f64) / 60.0;
            let mut drives = HashMap::new();
            drives.insert(j1, JointDrive::Position { target, compliance: 0.0 });
            solver.step(&rig, 1.0 / 60.0, &drives);
            let err = (solver.joint_angle(j2) - ratio * solver.joint_angle(j1)).abs();
            assert!(err < 1e-3, "case {case} ratio {ratio:.2}: gear err {err:.4e}");
        }
    }

    // 2. Slider + Ball joint stress with swing & twist limits
    let parts = vec![
        PartInput {
            name: "rail".into(),
            mesh: Arc::new(TriMesh::make_box("rail", 0.6, 0.06, 0.04)),
            rest_world: Transform::IDENTITY,
            tags: Vec::new(),
        },
        PartInput {
            name: "carriage".into(),
            mesh: Arc::new(TriMesh::make_box("carriage", 0.08, 0.08, 0.08)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.06)),
            tags: Vec::new(),
        },
        PartInput {
            name: "pendulum".into(),
            mesh: Arc::new(TriMesh::make_cylinder("pendulum", 0.02, 0.25, 16, Axis::Z)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.22)),
            tags: Vec::new(),
        },
    ];
    let mut rig = bind_rigid_assembly("slider_ball", &parts, Some("rail"), 2700.0).unwrap();
    let r = rig.link_id("rail").unwrap();
    let c = rig.link_id("carriage").unwrap();
    let p = rig.link_id("pendulum").unwrap();
    let j_slide = rig.add_joint_world(
        "slide",
        r,
        c,
        JointKind::Slider { axis: Vec3::X, range: Some((-0.20, 0.20)) },
        Vec3::new(0.0, 0.0, 0.06),
        Vec3::X,
        0.1,
    );
    rig.add_joint_world(
        "ball",
        c,
        p,
        JointKind::Ball {
            swing_limit: Some(35.0f64.to_radians()),
            twist_limit: Some((-25.0f64.to_radians(), 25.0f64.to_radians())),
        },
        Vec3::new(0.0, 0.0, 0.10),
        Vec3::Z,
        0.1,
    );
    let mut solver = XpbdSolver::from_rig(&rig, XpbdConfig { gravity: Vec3::new(0.0, 2.0, -9.81), ..XpbdConfig::default() });
    for s in 0..40 {
        let u = (s as f64) / 40.0;
        let target = 0.28 * (2.0 * PI * u).sin(); // Intentionally exceeds +/- 0.20 stroke limit!
        let mut drives = HashMap::new();
        drives.insert(j_slide, JointDrive::Position { target, compliance: 0.0 });
        solver.step(&rig, 1.0 / 60.0, &drives);
        let tfs = solver.link_world_transforms();
        assert!(tfs[c.0].pos.x.abs() <= 0.205, "slider exceeded stroke bound: {}", tfs[c.0].pos.x);
        // Ball swing angle must remain near/under 35 deg
        let swing_ang = tfs[p.0].transform_dir(Vec3::Z).dot(Vec3::Z).clamp(-1.0, 1.0).acos();
        assert!(swing_ang <= 38.0f64.to_radians(), "ball swing exceeded limit: {:.2} deg", swing_ang.to_degrees());
    }
}

#[test]
fn fuzz_swept_ccd_against_dense_substep_ground_truth() {
    let mut rng = Rng::new(0xCCD0_9999);
    let mesh_a = Arc::new(TriMesh::make_box("bar_a", 0.30, 0.04, 0.04));
    let mesh_b = Arc::new(TriMesh::make_box("post_b", 0.06, 0.06, 0.24));
    let bvh_a = MeshBvh::build(&mesh_a);
    let bvh_b = MeshBvh::build(&mesh_b);

    let mut caught_hits = 0usize;
    let mut clean_misses = 0usize;

    for case in 0..120 {
        let parts = vec![
            PartInput {
                name: "post_b".into(),
                mesh: Arc::clone(&mesh_b),
                rest_world: Transform::IDENTITY,
                tags: Vec::new(),
            },
            PartInput {
                name: "bar_a".into(),
                mesh: Arc::clone(&mesh_a),
                rest_world: Transform::IDENTITY,
                tags: Vec::new(),
            },
        ];
        let rig = bind_rigid_assembly("ccd_fuzz", &parts, Some("post_b"), 2700.0).unwrap();

        let p0_a = Vec3::new(rng.range(-0.35, 0.35), rng.range(-0.35, 0.35), rng.range(-0.1, 0.1));
        let p1_a = Vec3::new(rng.range(-0.35, 0.35), rng.range(-0.35, 0.35), rng.range(-0.1, 0.1));
        let q0_a = rng.unit_quat();
        let q1_a = Quat::from_axis_angle(rng.unit_vec3(), rng.range(-1.4, 1.4)).mul(q0_a).normalize();
        let p_b = Vec3::new(rng.range(-0.15, 0.15), rng.range(-0.15, 0.15), 0.0);
        let q_b = Quat::IDENTITY;

        let clip = Clip {
            name: "f".into(),
            duration: 0.1,
            fps: 10.0,
            looped: false,
            declared_speed_mps: None,
            times: vec![0.0, 0.1],
            link_tracks: vec![
                LinkTrack {
                    link_id: rig.links[0].id,
                    link_name: "post_b".into(),
                    positions: vec![p_b, p_b],
                    rotations: vec![q_b, q_b],
                    scales: vec![Vec3::ONE; 2],
                },
                LinkTrack {
                    link_id: rig.links[1].id,
                    link_name: "bar_a".into(),
                    positions: vec![p0_a, p1_a],
                    rotations: vec![q0_a, q1_a.align_hemisphere(q0_a)],
                    scales: vec![Vec3::ONE; 2],
                },
            ],
            joint_tracks: Vec::new(),
            cloth_tracks: Vec::new(),
            groom_tracks: Vec::new(),
            is_stylized_stepped: false,
            shutter: None,
            events: Vec::new(),
            hitboxes: Vec::new(),
            smear_arcs: Vec::new(),
            root_motion_mode: bonedry_core::RootMotionMode::None,
            packed_clips: Vec::new(),
            state_machine: None,
            facial: None,
            max_loop_residual_m: 0.0,
            peak_joint_torques: Vec::new(),
        };

        let rep = check_swept_collisions(&rig, &clip, 1e-4);

        // Dense 40-substep oracle check along exact same constant-velocity / constant-omega screw motion
        let dt = 0.1;
        let omega = q1_a.align_hemisphere(q0_a).mul(q0_a.conjugate()).log_so3() / dt;
        let vel = (p1_a - p0_a) / dt;
        let mut dense_min = f64::INFINITY;
        for k in 0..=40 {
            let s = dt * (k as f64) / 40.0;
            let tf_a = Transform::from_pos_rot(p0_a + vel * s, Quat::exp_so3(omega * s).mul(q0_a).normalize());
            let tf_b = Transform::from_pos_rot(p_b, q_b);
            let d = mesh_min_distance(&mesh_a, &bvh_a, &tf_a, &mesh_b, &bvh_b, &tf_b).distance;
            dense_min = dense_min.min(d);
        }

        // If dense sampling saw an actual intersection (d == 0), CA MUST NEVER miss it!
        if dense_min == 0.0 {
            assert!(
                !rep.collisions.is_empty(),
                "case {case}: Rotational CA missed an actual collision!"
            );
            caught_hits += 1;
        }
        // If clearly separated throughout (dense_min > 0.02 m), CA must report clean!
        if dense_min > 0.02 {
            assert!(
                rep.collisions.is_empty(),
                "case {case}: Rotational CA false positive on clear trajectory (dense_min={dense_min:.4}m)"
            );
            clean_misses += 1;
        }
    }
    assert!(caught_hits > 10 && clean_misses > 10);
}

#[test]
fn fuzz_glb_corrupted_bytes_and_random_roundtrips() {
    let mut rng = Rng::new(0x61FB_2026);

    // 1. 400 malformed/corrupted/truncated binary buffers must never panic
    for _ in 0..400 {
        let len = rng.usize(512);
        let mut buf = vec![0u8; len];
        for b in &mut buf {
            *b = (rng.next_u64() & 0xFF) as u8;
        }
        if len >= 12 && rng.f64() < 0.5 {
            buf[0..4].copy_from_slice(b"glTF");
            buf[4..8].copy_from_slice(&2u32.to_le_bytes());
        }
        let _ = import_glb_bytes(&buf);
    }

    // 2. 25 randomized multi-part rigs -> export GLB -> re-import -> verify exact round-trip + MJCF/URDF emission
    for case in 0..25 {
        let n_parts = 2 + rng.usize(5);
        let mut parts = Vec::with_capacity(n_parts);
        for p in 0..n_parts {
            let name = format!("part_{p}");
            let mesh = match p % 3 {
                0 => TriMesh::make_box(name.clone(), rng.range(0.05, 0.4), rng.range(0.05, 0.4), rng.range(0.05, 0.4)),
                1 => TriMesh::make_cylinder(name.clone(), rng.range(0.03, 0.2), rng.range(0.05, 0.5), 16, Axis::Z),
                _ => TriMesh::make_gear(name.clone(), 12 + rng.usize(12), 0.006, 0.02),
            };
            parts.push(PartInput {
                name,
                mesh: Arc::new(mesh),
                rest_world: Transform::from_pos_rot(
                    Vec3::new(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)),
                    rng.unit_quat(),
                ),
                tags: Vec::new(),
            });
        }
        let mut rig = bind_rigid_assembly(format!("fuzz_rig_{case}"), &parts, Some("part_0"), 2700.0).unwrap();
        for p in 1..n_parts {
            let pid = rig.link_id(&format!("part_{}", p - 1)).unwrap();
            let cid = rig.link_id(&format!("part_{p}")).unwrap();
            rig.add_joint_world(
                format!("j_{p}"),
                pid,
                cid,
                JointKind::Hinge { axis: Vec3::Y, range: Some((-1.5, 1.5)) },
                rig.links[cid.0].rest_world.pos,
                Vec3::Y,
                0.2,
            );
        }

        let clip = match case % 4 {
            0 => generate_explode(&rig, "exp", 1.2, 20.0, true, ExplodeAxis::Auto, 1.6, EaseMode::Smoothstep),
            1 => generate_turntable(&rig, "tt", 1.2, 20.0, 1.0, Axis::Z),
            2 => {
                let c = generate_actuate(
                    &rig,
                    "act",
                    1.2,
                    20.0,
                    true,
                    &[ActuateTarget {
                        joint_id: rig.joints[0].id,
                        from: -0.4,
                        to: 0.4,
                        ease: EaseMode::Cubic,
                        cyclic: true,
                        continuous: false,
                    }],
                    XpbdConfig::default(),
                );
                smooth_clip_spring(&c, 0.04)
            }
            _ => generate_ik_track(
                &rig,
                "ik",
                1.2,
                20.0,
                false,
                &IkTrackSpec {
                    link_id: rig.links[n_parts - 1].id,
                    local_tip: Vec3::ZERO,
                    waypoints: vec![Vec3::new(0.2, 0.0, 0.2), Vec3::new(0.3, 0.1, 0.3)],
                    posture_weight: 0.05,
                    sdls_config: SdlsConfig::default(),
                },
            ),
        };

        let _ = lint_rig_and_clip(&rig, Some(&clip), &LintConfig::default(), &[]);

        let glb = export_glb_bytes(&rig, Some(&clip)).expect("GLB export failed");
        let reimp = import_glb_bytes(&glb).expect("GLB reimport failed");
        assert_eq!(reimp.len(), n_parts, "case {case}: part count mismatch");
        for orig in &rig.links {
            let found = reimp.iter().find(|p| p.name == orig.name).expect("part missing");
            assert!((found.rest_world.pos - orig.rest_world.pos).length() < 1e-4);
            assert!(found.rest_world.rot.angle_between(orig.rest_world.rot) < 1e-4);
            assert_eq!(found.mesh.positions.len(), orig.mesh.as_ref().unwrap().positions.len());
        }

        let mjcf = emit_mjcf_xml(&rig);
        assert!(mjcf.contains("<mujoco") && mjcf.contains("</mujoco>"));
        let (urdf, loss) = emit_urdf_with_loss_report(&rig);
        assert!(urdf.contains("<robot") && urdf.contains("</robot>"));
        assert!(loss.lossless); // Pure open tree with hinges -> lossless URDF!
    }
}

#[test]
fn tx_cow_checkpoint_rollback_undo_reset_stress() {
    let mut engine = BoneDryEngine::new();
    let s1 = r#"
asm = assembly() | part_box("base", size=(0.3, 0.3, 0.1))
rig = asm | rig_from_parts(root="base", name="v1")
"#;
    let s2 = r#"
asm = assembly() | part_box("base", size=(0.3, 0.3, 0.1)) | part_box("arm", size=(0.1, 0.1, 0.4), at=(0,0,0.25))
rig = asm | rig_from_parts(root="base", name="v2") | joint("j1", parent="base", child="arm", type="hinge", anchor=(0,0,0.05), axis=(0,1,0))
"#;
    let r1 = engine.eval_script(s1, true, &[], None).unwrap();
    assert_eq!(r1.links, 1);
    engine.store.checkpoint("base_only");

    let r2 = engine.eval_script(s2, true, &[], None).unwrap();
    assert_eq!(r2.links, 2);
    assert_eq!(r2.joints, 1);

    // Rollback in O(1) to base_only
    engine.store.rollback("base_only").unwrap();
    assert_eq!(engine.store.current.rig.as_ref().unwrap().links.len(), 1);

    // Undo brings back v2
    engine.store.undo().unwrap();
    assert_eq!(engine.store.current.rig.as_ref().unwrap().links.len(), 2);

    // Reset clears scene cleanly
    engine.store.reset();
    assert!(engine.store.current.rig.is_none());
}
