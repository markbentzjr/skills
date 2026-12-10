use bonedry_bind::{
    bake_twist_bones, bind_geodesic_voxel, build_standard_biped_rig, deform_cor, deform_dqs,
    deform_lbs, GvbConfig, TwistBakeSpec,
};
use bonedry_cli::BoneDryEngine;
use bonedry_core::{
    Axis, Clip, DeformMode, LinkTrack, Quat, RigGraph, Transform, TriMesh, Vec3,
};
use bonedry_export::export_glb_bytes;
use bonedry_lint::{lint_rig_and_clip, LintConfig};
use bonedry_motion::{
    generate_walk_cycle, transition_inertial_quintic, QuinticInertializer, StrideWheelConfig,
};
use bonedry_solve::{solve_fabrik_chain, solve_fabrik_multi_branch, FabrikConfig};
use std::sync::Arc;

#[test]
fn gvb_cor_eliminates_lbs_candy_wrapper_and_twist_bake_fixes_lbs() {
    // Build a 2-bone limb capsule along +Z from z=0 to z=0.80, radius=0.09
    let mut rig = RigGraph::new("twist_arm");
    let b0 = rig.add_bone_world("upper", None, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.40), None);
    let b1 = rig.add_bone_world("lower", Some(b0), Vec3::new(0.0, 0.0, 0.40), Vec3::new(0.0, 0.0, 0.80), None);

    let radius = 0.09;
    let mesh = Arc::new(
        TriMesh::make_capsule("arm_cap", radius, 0.64, 24, 5, Axis::Z)
            .transformed(&Transform::from_pos(Vec3::new(0.0, 0.0, 0.40))),
    );
    let cfg = GvbConfig {
        resolution: 40,
        stiffness: 0.35, // Smooth blend zone at midpoint z ~ 0.40
        compute_cor: true,
        deform_mode: DeformMode::Cor,
    };
    let (skinned, cache) =
        bind_geodesic_voxel(&rig, Arc::clone(&mesh), Transform::IDENTITY, &[b0, b1], &cfg).unwrap();

    // Verify exact partition of unity on every vertex
    for w in &skinned.weights {
        let sum: f32 = w.iter().sum();
        assert!((sum - 1.0).abs() < 1e-4, "weight sum drift: {sum}");
    }
    assert!(skinned.cor_centers.is_some());

    // Verify decoupled O(V) stiffness retuning works without re-running Dijkstra
    let (_, w_soft) = bonedry_bind::gvb::evaluate_weights_from_cache(&cache, 0.05);
    let (_, w_stiff) = bonedry_bind::gvb::evaluate_weights_from_cache(&cache, 0.95);
    let soft_max_avg: f32 = w_soft.iter().map(|w| w[0]).sum::<f32>() / (w_soft.len() as f32);
    let stiff_max_avg: f32 = w_stiff.iter().map(|w| w[0]).sum::<f32>() / (w_stiff.len() as f32);
    assert!(stiff_max_avg >= soft_max_avg);

    // Twist lower bone by 170 degrees around +Z (classic candy-wrapper stress test!)
    let twist_q = Quat::from_axis_angle(Vec3::Z, 170.0f64.to_radians());
    let poses = vec![
        rig.links[b0.0].rest_world,
        Transform::from_pos_rot(rig.links[b1.0].rest_world.pos, twist_q.mul(rig.links[b1.0].rest_world.rot)),
    ];

    let def_lbs = deform_lbs(&skinned, &poses);
    let def_dqs = deform_dqs(&skinned, &poses);
    let def_cor = deform_cor(&skinned, &poses);

    // Measure minimum radial cross-section in the middle blend zone (0.32 <= z <= 0.48)
    let min_mid_r = |verts: &[Vec3]| -> f64 {
        mesh.positions
            .iter()
            .enumerate()
            .filter(|(_, p)| p.z >= 0.34 && p.z <= 0.46)
            .map(|(i, _)| (verts[i].x * verts[i].x + verts[i].y * verts[i].y).sqrt())
            .fold(f64::INFINITY, f64::min)
    };

    let r_lbs = min_mid_r(&def_lbs);
    let r_dqs = min_mid_r(&def_dqs);
    let r_cor = min_mid_r(&def_cor);

    // LBS MUST exhibit severe candy-wrapper pinch (< 35% of rest radius),
    // while CoR & DQS preserve > 92% of original radius!
    assert!(r_lbs < 0.35 * radius, "expected LBS candy-wrapper collapse, got r_lbs={r_lbs:.4}");
    assert!(r_cor > 0.92 * radius, "CoR collapsed unexpectedly: r_cor={r_cor:.4}");
    assert!(r_dqs > 0.92 * radius, "DQS collapsed unexpectedly: r_dqs={r_dqs:.4}");

    // Verify SKIN_COLLAPSE lint catches LBS collapse and clears CoR!
    let mut rig_lbs = rig.clone();
    let mut sm_lbs = skinned.clone();
    sm_lbs.deform_mode = DeformMode::Lbs;
    rig_lbs.skinned_meshes.push(sm_lbs);

    let mut twist_clip = Clip::new("twist", 1.0, 10.0, false);
    let n = twist_clip.num_frames();
    twist_clip.link_tracks = vec![
        LinkTrack {
            link_id: b0,
            link_name: "upper".into(),
            positions: vec![rig.links[b0.0].rest_world.pos; n],
            rotations: vec![rig.links[b0.0].rest_world.rot; n],
            scales: vec![Vec3::ONE; n],
        },
        LinkTrack {
            link_id: b1,
            link_name: "lower".into(),
            positions: vec![rig.links[b1.0].rest_world.pos; n],
            rotations: (0..n)
                .map(|i| {
                    let ang = 170.0f64.to_radians() * (i as f64) / ((n - 1) as f64);
                    Quat::from_axis_angle(Vec3::Z, ang).mul(rig.links[b1.0].rest_world.rot)
                })
                .collect(),
            scales: vec![Vec3::ONE; n],
        },
    ];

    let rep_lbs = lint_rig_and_clip(&rig_lbs, Some(&twist_clip), &LintConfig::default(), &[]);
    assert!(
        rep_lbs.issues.iter().any(|i| i.code == "SKIN_COLLAPSE"),
        "expected SKIN_COLLAPSE warning on 170-deg LBS twist"
    );

    let mut rig_cor = rig.clone();
    rig_cor.skinned_meshes.push(skinned);
    let rep_cor = lint_rig_and_clip(&rig_cor, Some(&twist_clip), &LintConfig::default(), &[]);
    assert!(
        !rep_cor.issues.iter().any(|i| i.code == "SKIN_COLLAPSE"),
        "CoR should not trigger SKIN_COLLAPSE: {}",
        rep_cor.format_compact()
    );

    // Verify Swing-Twist bone baking distributes twist into 3 twist bones
    let mut clip_baked = twist_clip.clone();
    let twist_ids = bake_twist_bones(
        &mut rig_lbs,
        Some(&mut clip_baked),
        &TwistBakeSpec { limb_link: b1, count: 3 },
    )
    .unwrap();
    assert_eq!(twist_ids.len(), 3);
    // Final frame twist bones should have monotonically increasing fractional twist around Z
    let last_t = clip_baked.duration;
    let mut prev_ang = 0.0f64;
    for tid in &twist_ids {
        let tf = clip_baked.sample_link_pose(*tid, last_t).unwrap();
        let ang = tf.rot.angle_between(rig_lbs.links[tid.0].rest_world.rot);
        assert!(ang > prev_ang + 0.1, "twist bone angles should increase along limb");
        prev_ang = ang;
    }
}

#[test]
fn fabrik_single_chain_cone_limits_and_multi_branch() {
    // 1. Single 4-bone chain with exact bone length preservation
    let init = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 0.3),
        Vec3::new(0.0, 0.0, 0.6),
        Vec3::new(0.0, 0.0, 0.9),
        Vec3::new(0.0, 0.0, 1.2),
    ];
    let target = Vec3::new(0.75, 0.25, 0.55);
    let res = solve_fabrik_chain(&init, target, &FabrikConfig::default());
    assert!(res.reachable);
    assert!(res.final_error_m < 1e-4, "FABRIK error too high: {}", res.final_error_m);
    for i in 0..4 {
        let l = (res.positions[i + 1] - res.positions[i]).length();
        assert!((l - 0.3).abs() < 1e-8, "FABRIK altered bone length: {l}");
    }

    // 2. Cone-limited FABRIK: max 25 deg per joint cannot reach 180-deg fold-back
    let cone_cfg = FabrikConfig {
        max_iterations: 40,
        tolerance_m: 1e-5,
        cone_limits_rad: Some(vec![25.0f64.to_radians(); 4]),
    };
    let res_cone = solve_fabrik_chain(&init, Vec3::new(0.0, 0.0, -0.5), &cone_cfg);
    for i in 1..4 {
        let d_prev = (res_cone.positions[i] - res_cone.positions[i - 1]).normalize_or_zero();
        let d_cur = (res_cone.positions[i + 1] - res_cone.positions[i]).normalize_or_zero();
        let ang = d_prev.dot(d_cur).clamp(-1.0, 1.0).acos();
        assert!(ang <= 25.5f64.to_radians(), "FABRIK violated cone limit: {:.2} deg", ang.to_degrees());
    }

    // 3. Multi-branch FABRIK sharing a torso sub-base
    let branches = vec![
        vec![Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 0.3, 1.0), Vec3::new(0.0, 0.6, 1.0)],
        vec![Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, -0.3, 1.0), Vec3::new(0.0, -0.6, 1.0)],
    ];
    let targets = vec![Vec3::new(0.4, 0.35, 1.15), Vec3::new(0.35, -0.40, 0.90)];
    let (sub_base, solved) = solve_fabrik_multi_branch(Vec3::new(0.0, 0.0, 1.0), &branches, &targets, 32, 1e-4);
    assert!((solved[0][0] - sub_base).length() < 1e-9);
    assert!((solved[1][0] - sub_base).length() < 1e-9);
    assert!((solved[0][2] - targets[0]).length() < 2e-2);
    assert!((solved[1][2] - targets[1]).length() < 2e-2);
}

#[test]
fn bollo_quintic_inertializer_never_overshoots_over_200_cases() {
    let mut seed = 0xB011_0516u64;
    let mut next_f = || -> f64 {
        seed ^= seed >> 12;
        seed ^= seed << 25;
        seed ^= seed >> 27;
        ((seed.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64) / ((1u64 << 53) as f64)
    };

    for case in 0..200 {
        let x0 = 0.01 + 5.0 * next_f();
        let v0 = -40.0 + 80.0 * next_f();
        let dur = 0.05 + 1.0 * next_f();
        let iq = QuinticInertializer::new(x0, v0, dur);

        assert!((iq.eval(0.0) - x0).abs() < 1e-9);
        assert!((iq.eval_vel(0.0) - v0).abs() < 1e-9);
        assert!(iq.eval(iq.t1).abs() < 1e-9);
        assert!(iq.eval_vel(iq.t1).abs() < 1e-9);
        assert_eq!(iq.eval(iq.t1 + 0.1), 0.0);

        for s in 0..=100 {
            let t = iq.t1 * (s as f64) / 100.0;
            let val = iq.eval(t);
            assert!(
                val >= -1e-9,
                "case {case}: Bollo quintic overshot below zero! val={val:.6e} (x0={x0:.3}, v0={v0:.3}, t1={:.3})",
                iq.t1
            );
        }
    }
}

#[test]
fn overgrowth_walk_cycle_zero_foot_slide_and_gltf_skins_export() {
    let rig = build_standard_biped_rig("walker", &GvbConfig { resolution: 32, ..GvbConfig::default() })
        .expect("biped rig should build");
    let cfg = StrideWheelConfig {
        stride_length_m: 0.90,
        speed_mps: 1.25,
        step_height_m: 0.11,
        lean_gain: 0.08,
        bounce_m: 0.03,
        arm_swing_rad: 0.40,
        secondary_halflife: 0.08,
    };
    let clip = generate_walk_cycle(&rig, "walk", 60.0, &cfg);

    // 1. Check zero FOOT_SLIDE, zero FLOOR_PENETRATION, zero SKIN_WEIGHT_SUM, zero SKIN_COLLAPSE!
    let rep = lint_rig_and_clip(
        &rig,
        Some(&clip),
        &LintConfig { check_swept_collision: false, ..LintConfig::default() },
        &[],
    );
    assert!(
        !rep.issues.iter().any(|i| matches!(
            i.code.as_str(),
            "FOOT_SLIDE" | "FLOOR_PENETRATION" | "SKIN_WEIGHT_SUM" | "SKIN_COLLAPSE" | "QUAT_HEMISPHERE_FLIP"
        )),
        "walk cycle failed organic lint:\n{}",
        rep.format_compact()
    );

    // 2. Deliberately corrupt declared_speed_mps -> FOOT_SLIDE MUST fire!
    let mut bad_clip = clip.clone();
    bad_clip.declared_speed_mps = Some(0.50); // Actual stance speed is 1.25 -> 0.75 m/s slide!
    let rep_bad = lint_rig_and_clip(
        &rig,
        Some(&bad_clip),
        &LintConfig { check_swept_collision: false, ..LintConfig::default() },
        &[],
    );
    assert!(
        rep_bad.issues.iter().any(|i| i.code == "FOOT_SLIDE"),
        "FOOT_SLIDE lint failed to catch 0.75 m/s speed mismatch!"
    );

    // 3. Test Bollo quintic transition between slow walk and fast run
    let run_clip = generate_walk_cycle(
        &rig,
        "run",
        60.0,
        &StrideWheelConfig { stride_length_m: 1.2, speed_mps: 2.2, ..cfg.clone() },
    );
    let spliced = transition_inertial_quintic(&clip, &run_clip, 0.25, "walk_to_run");
    assert!(spliced.num_frames() > clip.num_frames());

    // 4. Export skinned animated .glb and verify glTF 2.0 `skins` + `JOINTS_0` + `WEIGHTS_0` + `inverseBindMatrices`
    let glb = export_glb_bytes(&rig, Some(&clip)).expect("skinned GLB export failed");
    assert_eq!(&glb[0..4], b"glTF");
    let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let json_str = std::str::from_utf8(&glb[20..20 + json_len]).unwrap();
    let gltf: serde_json::Value = serde_json::from_str(json_str).unwrap();
    assert!(gltf["skins"].as_array().map_or(false, |s| s.len() == 1));
    assert!(gltf["skins"][0]["inverseBindMatrices"].is_u64());
    assert_eq!(gltf["skins"][0]["joints"].as_array().unwrap().len(), rig.links.len());
    assert!(gltf["meshes"][0]["primitives"][0]["attributes"]["JOINTS_0"].is_u64());
    assert!(gltf["meshes"][0]["primitives"][0]["attributes"]["WEIGHTS_0"].is_u64());
    assert!(gltf["animations"].as_array().map_or(false, |a| a.len() == 1));
}

#[test]
fn dsl_end_to_end_biped_walk_cycle_and_transition() {
    let script = r#"
units("m")
hero = biped_rig("hero", res=32, stiffness=0.5, cor=true, mode="cor")
walk = animate(hero, fps=30, loop=true, name="walk")
  | walk_cycle(stride=0.90, speed=1.20, step_height=0.11, lean=0.09, bounce=0.03)
  | lint(swept_collision=false, foot_slide=true, skin_collapse=true, loop_closure=true)
"#;
    let mut engine = BoneDryEngine::new();
    let out = engine.eval_script(script, false, &[], None).expect("biped DSL eval failed");
    assert!(out.links >= 14);
    assert!(out.clip_frames.unwrap_or(0) >= 20);
}
