use bonedry_bind::{bind_rigid_assembly, PartInput};
use bonedry_cli::BoneDryEngine;
use bonedry_core::{Transform, TriMesh, Vec3};
use bonedry_solve::{ColliderSet, CollisionResolveConfig, resolve_clip_collisions};
use std::sync::Arc;
use std::time::Instant;

#[test]
fn gjk_epa_exact_separation_and_penetration_oracle() {
    let box_a = TriMesh::make_box("a", 0.20, 0.20, 0.20); // half-extent 0.10
    let box_b = TriMesh::make_box("b", 0.20, 0.20, 0.20); // half-extent 0.10

    let parts = vec![
        PartInput {
            name: "a".into(),
            mesh: Arc::new(box_a),
            rest_world: Transform::from_pos(Vec3::ZERO),
            tags: vec![],
        },
        PartInput {
            name: "b".into(),
            mesh: Arc::new(box_b),
            rest_world: Transform::from_pos(Vec3::new(0.25, 0.0, 0.0)),
            tags: vec![],
        },
    ];
    let mut rig = bind_rigid_assembly("oracle", &parts, None, 1000.0).unwrap();
    rig.links[0].is_static = false;
    rig.links[1].is_static = false;
    let cs = ColliderSet::from_rig(&rig);
    let mut scratch = cs.make_scratch();

    // Case 1: Separated by exactly 0.030 m (centers 0.23 m apart)
    let poses_sep = vec![
        Transform::from_pos(Vec3::ZERO),
        Transform::from_pos(Vec3::new(0.23, 0.0, 0.0)),
    ];
    cs.detect_contacts_into(&poses_sep, 0.05, &mut scratch);
    assert_eq!(scratch.contacts.len(), 1);
    let c = scratch.contacts[0];
    assert!(
        (c.signed_dist - 0.03).abs() < 1e-5,
        "expected signed_dist 0.03, got {}",
        c.signed_dist
    );
    assert!(
        (c.normal.x - 1.0).abs() < 1e-4,
        "expected normal +X (A->B), got {:?}",
        c.normal
    );

    // Case 2: Penetrating by exactly 0.040 m (centers 0.16 m apart)
    let poses_pen = vec![
        Transform::from_pos(Vec3::ZERO),
        Transform::from_pos(Vec3::new(0.16, 0.0, 0.0)),
    ];
    cs.detect_contacts_into(&poses_pen, 0.05, &mut scratch);
    assert_eq!(scratch.contacts.len(), 1);
    let cp = scratch.contacts[0];
    assert!(
        (cp.signed_dist + 0.04).abs() < 2e-4,
        "expected signed_dist -0.04, got {}",
        cp.signed_dist
    );
    assert!(
        (cp.normal.x - 1.0).abs() < 1e-3,
        "expected penetration normal +X (push A along -X, B along +X), got {:?}",
        cp.normal
    );

    // Case 3: Beyond margin -> 0 contacts (fast broadphase/warm-start reject)
    let poses_far = vec![
        Transform::from_pos(Vec3::ZERO),
        Transform::from_pos(Vec3::new(0.30, 0.0, 0.0)),
    ];
    cs.detect_contacts_into(&poses_far, 0.02, &mut scratch);
    assert!(scratch.contacts.is_empty());
}

#[test]
fn avoid_collisions_prevents_obstacle_penetration_and_passes_strict_swept_ccd() {
    let base_rig = r#"
        asm = assembly()
          | part_box("base", size=(0.40, 0.30, 0.08), at=(0.0, 0.0, 0.04))
          | part_box("arm", size=(0.36, 0.06, 0.06), at=(0.18, 0.0, 0.14))
          | part_box("post", size=(0.08, 0.08, 0.26), at=(0.0, 0.22, 0.15))
        rig = asm | rig_from_parts(root="base", name="guarded_arm")
          | joint("j_arm", parent="base", child="arm", type="hinge", anchor=(0, 0, 0.14), axis=(0, 0, 1))
          | joint("j_post", parent="base", child="post", type="fixed")
    "#;

    // 1. Without avoid_collisions(): guaranteed SWEPT_INTERPENETRATION failure under --strict
    let mut e_raw = BoneDryEngine::new_in_memory();
    let code_raw = format!(
        r#"{base_rig}
        clip = rig | animate(name="raw_hit", duration=1.0, fps=30, loop=false)
          | actuate("j_arm", from=0, to=120)
          | lint(swept_collision=true, ldlj=false)
        "#
    );
    let err_raw = e_raw.eval_script(&code_raw, true, &[], None);
    assert!(
        err_raw.is_err(),
        "baseline colliding clip must fail strict swept-CCD lint"
    );

    // 2. With avoid_collisions(mode="auto"): passes --strict with ZERO swept collisions!
    for mode in ["auto", "project"] {
        let mut e_safe = BoneDryEngine::new_in_memory();
        let code_safe = format!(
            r#"{base_rig}
            clip = rig | animate(name="safe_sweep", duration=1.0, fps=30, loop=false)
              | actuate("j_arm", from=0, to=120)
              | avoid_collisions(margin=0.005, mode="{mode}", swept=true)
              | lint(swept_collision=true, ldlj=false)
            "#
        );
        let res = e_safe
            .eval_script(&code_safe, true, &[], None)
            .unwrap_or_else(|e| panic!("avoid_collisions(mode={mode}) failed strict lint: {e}"));
        assert!(
            res.lint.is_none(),
            "expected 0-token clean lint for mode={mode}, got {:?}",
            res.lint
        );
        assert_eq!(res.clip_frames, Some(31));
    }

    // 3. Pure XPBD unilateral contact mode="solver": physically stalls at obstacle with zero deep penetration!
    let mut e_xpbd = BoneDryEngine::new_in_memory();
    let code_xpbd = format!(
        r#"{base_rig}
        clip = rig | animate(name="xpbd_stop", duration=1.0, fps=30, loop=false)
          | actuate("j_arm", from=0, to=120)
          | avoid_collisions(margin=0.006, mode="solver")
          | lint(swept_collision=true, ldlj=false)
        "#
    );
    let res_xpbd = e_xpbd
        .eval_script(&code_xpbd, true, &[], None)
        .unwrap_or_else(|e| panic!("avoid_collisions(mode=solver) failed strict lint: {e}"));
    assert!(
        res_xpbd.lint.is_none(),
        "expected clean XPBD unilateral contact stop, got {:?}",
        res_xpbd.lint
    );
}

#[test]
fn avoid_collisions_prevents_multilink_self_collision_and_passes_strict() {
    // 3-link serial chain where link3 folds 175 deg straight back into link1!
    let base_rig = r#"
        asm = assembly()
          | part_box("base",  size=(0.14, 0.14, 0.06), at=(0.0,  0.0, 0.03))
          | part_box("link1", size=(0.24, 0.06, 0.06), at=(0.12, 0.0, 0.09))
          | part_box("link2", size=(0.22, 0.055, 0.055), at=(0.35, 0.0, 0.09))
          | part_box("link3", size=(0.22, 0.055, 0.055), at=(0.57, 0.0, 0.09))
        rig = asm | rig_from_parts(root="base", name="self_fold_chain")
          | joint("j1", parent="base",  child="link1", type="hinge", anchor=(0.0,  0.0, 0.09), axis=(0, 0, 1))
          | joint("j2", parent="link1", child="link2", type="hinge", anchor=(0.24, 0.0, 0.09), axis=(0, 0, 1))
          | joint("j3", parent="link2", child="link3", type="hinge", anchor=(0.46, 0.0, 0.09), axis=(0, 0, 1))
    "#;

    // Without guard: link3 folds directly through link1 -> fails strict swept CCD!
    let mut e_bad = BoneDryEngine::new_in_memory();
    let code_bad = format!(
        r#"{base_rig}
        clip = rig | animate(name="fold_hit", duration=1.0, fps=30, loop=false)
          | actuate("j2", from=0, to=155)
          | actuate("j3", from=0, to=125)
          | lint(swept_collision=true, ldlj=false)
        "#
    );
    assert!(
        e_bad.eval_script(&code_bad, true, &[], None).is_err(),
        "self-folding chain must fail strict swept-CCD without avoid_collisions"
    );

    // With avoid_collisions(): self-collision prevented cleanly -> passes --strict!
    let mut e_ok = BoneDryEngine::new_in_memory();
    let code_ok = format!(
        r#"{base_rig}
        clip = rig | animate(name="fold_safe", duration=1.0, fps=30, loop=false)
          | actuate("j2", from=0, to=155)
          | actuate("j3", from=0, to=125)
          | avoid_collisions(margin=0.005, mode="auto", swept=true)
          | lint(swept_collision=true, ldlj=false)
        "#
    );
    let res = e_ok
        .eval_script(&code_ok, true, &[], None)
        .expect("self-folding chain with avoid_collisions must pass strict lint");
    assert!(res.lint.is_none());
}

#[test]
fn ik_track_with_collision_avoidance_passes_strict() {
    let code = r#"
        asm = assembly()
          | part_cyl("base", r=0.10, h=0.08, axis=z, at=(0, 0, 0.04))
          | part_box("upper", size=(0.26, 0.05, 0.05), at=(0.13, 0, 0.14))
          | part_box("forearm", size=(0.24, 0.045, 0.045), at=(0.38, 0, 0.14))
          | part_cyl("obstacle", r=0.05, h=0.28, axis=z, at=(0.16, 0.18, 0.14))
        rig = asm | rig_from_parts(root="base", name="ik_arm")
          | joint("j1", parent="base", child="upper", type="hinge", anchor=(0, 0, 0.14), axis=(0, 0, 1), range=(-150, 150))
          | joint("j2", parent="upper", child="forearm", type="hinge", anchor=(0.26, 0, 0.14), axis=(0, 0, 1), range=(-140, 140))
          | joint("j_obs", parent="base", child="obstacle", type="fixed")
        clip = rig | animate(name="reach_safe", duration=1.0, fps=30, loop=false)
          | ik_track("forearm", tip=(0.12, 0, 0), path=[(0.48, 0.0, 0.14), (0.28, 0.24, 0.14), (0.05, 0.38, 0.14)], avoid_collisions=true, margin=0.005)
          | avoid_collisions(margin=0.005, mode="project", swept=true)
          | lint(swept_collision=true, ldlj=false)
    "#;
    let mut engine = BoneDryEngine::new_in_memory();
    let res = engine
        .eval_script(code, true, &[], None)
        .expect("collision-avoiding IK track must pass strict swept-CCD");
    assert!(res.lint.is_none());
}

#[test]
fn ultra_optimized_collision_throughput_benchmark() {
    // Load the real 6-part Forma 4-DOF arm + obstacle pillar and benchmark warm-started GJK/EPA
    // queries + full 60-frame clip collision resolution.
    let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let arm_glb = root.join("examples/forma_planner/arm.glb");
    let script = format!(
        r#"
        asm = load("{}")
        rig = asm | rig_from_parts(root="base", name="forma_arm_bench")
          | joint("j_yaw",      parent="base",      child="turret",     type="hinge", anchor=(0, 0, 0.082), axis=(0, 0, 1), range=(-160, 160))
          | joint("j_shoulder", parent="turret",    child="upper_arm",  type="hinge", anchor=(0, 0, 0.200), axis=(0, 1, 0), range=(-65, 85))
          | joint("j_elbow",    parent="upper_arm", child="forearm",    type="hinge", anchor=(0, 0, 0.480), axis=(0, 1, 0), range=(-110, 95))
          | joint("j_wrist",    parent="forearm",   child="wrist_tool", type="hinge", anchor=(0.26, 0, 0.480), axis=(0, 1, 0), range=(-110, 110))
          | joint("j_pillar",   parent="base",      child="pillar",     type="fixed", anchor=(0.20, 0.22, 0.04))
        clip = rig | animate(name="sweep", duration=1.0, fps=60, loop=false)
          | actuate("j_yaw", from=0, to=90)
          | actuate("j_shoulder", from=0, to=45)
        "#,
        arm_glb.display()
    );
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(&script, false, &[], None).unwrap();
    let rig = engine.store.current.rig.as_deref().unwrap().clone();
    let active_key = engine.store.current.active_clip.clone().unwrap();
    let clip = (*engine.store.current.clips[&active_key]).clone();

    let cs = ColliderSet::from_rig(&rig);
    let mut scratch = cs.make_scratch();
    let poses = clip.sample_all_links(&rig, 0.5);

    let iters = 10_000usize;
    let t0 = Instant::now();
    for _ in 0..iters {
        cs.detect_contacts_into(&poses, 0.005, &mut scratch);
    }
    let dt_us = t0.elapsed().as_secs_f64() * 1e6 / (iters as f64);

    let t1 = Instant::now();
    let (_resolved, rep) = resolve_clip_collisions(&rig, &clip, &CollisionResolveConfig::default());
    let resolve_ms = t1.elapsed().as_secs_f64() * 1e3;

    eprintln!(
        "[bench collision] 6-link Forma arm ({} hull pairs): {:.2} us/step ({:.0} steps/sec), 60f resolve={:.2} ms (min_clr_after={:.4}m)",
        cs.hull_pairs.len(),
        dt_us,
        1e6 / dt_us.max(1e-6),
        resolve_ms,
        rep.min_clearance_after_m
    );
    // Sanity bound even in unoptimized debug test mode
    assert!(dt_us < 500.0, "detect_contacts_into unexpectedly slow: {dt_us:.2} us");
}
