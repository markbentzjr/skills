use bonedry_cli::BoneDryEngine;
use bonedry_export::import_glb_bytes;
use bonedry_robotics::UrdfLossReport;
use std::fs;
use std::path::PathBuf;

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("bonedry_e2e_{tag}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn e2e_dsl_four_bar_and_gear_roundtrip_all_formats() {
    let out_dir = temp_dir("clean");
    let script = r#"
units("m")

asm = assembly()
  | part_box("base", size=(0.40, 0.16, 0.05), at=(0.15, 0, -0.025), color=(0.32, 0.36, 0.42))
  | part_box("upper", size=(0.05, 0.05, 0.28), at=(0.0, 0, 0.14), color=(0.82, 0.46, 0.22))
  | part_box("forearm", size=(0.24, 0.04, 0.04), at=(0.12, 0, 0.28), color=(0.24, 0.58, 0.78))
  | part_gear("drive_g", teeth=20, module=0.005, thickness=0.018, at=(0.0, 0.09, 0.04), rot=(90, 0, 0), color=(0.76, 0.78, 0.82))
  | part_gear("pinion_g", teeth=10, module=0.005, thickness=0.018, at=(0.085, 0.09, 0.04), rot=(90, 0, 0), color=(0.88, 0.72, 0.28))

rig = asm
  | rig_from_parts(root="base", name="mech_arm")
  | joint("shoulder", parent="base", child="upper", type="hinge", anchor=(0,0,0.0), axis=(0,1,0), range=(-60, 60))
  | joint("elbow", parent="upper", child="forearm", type="hinge", anchor=(0,0,0.28), axis=(0,1,0), range=(-90, 90))
  | joint("g_master", parent="base", child="drive_g", type="hinge", anchor=(0,0.09,0.04), axis=(0,1,0))
  | joint("g_slave", parent="base", child="pinion_g", type="hinge", anchor=(0.085,0.09,0.04), axis=(0,1,0))
  | gear_couple("gear_2to1", master="g_master", slave="g_slave", ratio=-2.0)
  | loop_connect("aux_stay", a="base", anchor_a=(0.25, 0, 0.0), b="forearm", anchor_b=(0.12, 0, 0.0), compliance=0.001)
  | tendon("assist_cable", via=[("base", (0.15, 0, 0.02)), ("upper", (0.0, 0, 0.10))], stiffness=400)
  | contact_exclude("drive_g", "pinion_g")
  | contact_exclude("base", "forearm")
  | auto_inertia(density=2700)

clip = animate(rig, duration=1.6, fps=30, loop=true, name="cycle")
  | actuate("g_master", from=0, to=90, ease="cubic", cyclic=true)
  | smooth(mode="spring", halflife=0.04)
  | lint(swept_collision=true, ldlj=true, loop_closure=true)

export(rig, clip, out=["strip_8f.png", "mech_arm.glb", "mech_arm.mjcf", "mech_arm.urdf", "mech_arm.ue.glb"])
"#;

    let mut engine = BoneDryEngine::new();
    let res = engine
        .eval_script(script, false, &[], Some(&out_dir))
        .expect("e2e script should evaluate");

    assert_eq!(res.links, 5);
    assert_eq!(res.joints, 4);
    assert!(res.total_mass_kg > 0.5);
    assert!(res.exported.len() >= 6); // png, glb, mjcf, urdf, urdf loss report, ue.glb

    // 1. Validate PNG signature & 1280x480 IHDR dimensions
    let png = fs::read(out_dir.join("strip_8f.png")).unwrap();
    assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
    let w = u32::from_be_bytes(png[16..20].try_into().unwrap());
    let h = u32::from_be_bytes(png[20..24].try_into().unwrap());
    assert_eq!((w, h), (1280, 480));

    // 2. Validate GLB round-trip through importer
    let glb = fs::read(out_dir.join("mech_arm.glb")).unwrap();
    assert_eq!(&glb[0..4], b"glTF");
    let reimported = import_glb_bytes(&glb).expect("GLB should round-trip cleanly");
    assert_eq!(reimported.len(), 5);
    assert!(reimported.iter().any(|p| p.name == "drive_g"));

    // 3. Validate MJCF XML contains radian compiler, exact inertial, equality, tendon, actuator
    let mjcf = fs::read_to_string(out_dir.join("mech_arm.mjcf")).unwrap();
    assert!(mjcf.contains("angle=\"radian\""));
    assert!(mjcf.contains("<inertial"));
    assert!(mjcf.contains("<equality>"));
    assert!(mjcf.contains("<tendon>"));
    assert!(mjcf.contains("<actuator>"));

    // 4. Validate URDF + explicit export_loss_report.json
    let urdf = fs::read_to_string(out_dir.join("mech_arm.urdf")).unwrap();
    assert!(urdf.contains("<robot name=\"mech_arm\">"));
    assert!(urdf.contains("<mimic joint=\"g_master\""));
    let loss_str = fs::read_to_string(out_dir.join("mech_arm.export_loss_report.json")).unwrap();
    let loss: UrdfLossReport = serde_json::from_str(&loss_str).unwrap();
    assert!(!loss.lossless);
    assert!(loss
        .dropped_features
        .iter()
        .any(|d| d.kind == "closed_loop_constraint" && d.name == "aux_stay"));
    assert!(loss
        .dropped_features
        .iter()
        .any(|d| d.kind == "tendon" && d.name == "assist_cable"));
    assert!(loss
        .approximated_features
        .iter()
        .any(|a| a.kind == "gear_couple_as_mimic"));

    // 5. Validate UE5 addon `.ue.glb` export
    let ue_glb = fs::read(out_dir.join("mech_arm.ue.glb")).unwrap();
    assert_eq!(&ue_glb[0..4], b"glTF");

    let _ = fs::remove_dir_all(&out_dir);
}

#[test]
fn e2e_intentional_collision_caught_and_rendered_red() {
    let out_dir = temp_dir("collision");
    let script = r#"
asm = assembly()
  | part_box("base", size=(0.50, 0.30, 0.04), at=(0.0, 0.0, -0.02), color=(0.35, 0.38, 0.44))
  | part_box("arm", size=(0.36, 0.04, 0.04), at=(0.18, 0.0, 0.08), color=(0.25, 0.60, 0.85))
  | part_box("obstacle", size=(0.07, 0.07, 0.20), at=(0.0, 0.20, 0.10), color=(0.55, 0.58, 0.62))

rig = asm
  | rig_from_parts(root="base", name="collision_demo")
  | joint("swing", parent="base", child="arm", type="hinge", anchor=(0.0, 0.0, 0.08), axis=(0, 0, 1))
  | joint("obs_fix", parent="base", child="obstacle", type="fixed", anchor=(0.0, 0.20, 0.0))
  | auto_inertia(density=2700)

clip = animate(rig, duration=1.0, fps=20, loop=false, name="hit_clip")
  | actuate("swing", from=0, to=120, ease="linear", cyclic=false)
  | lint(swept_collision=true)

export(rig, clip, out=["collision_8f.png"])
"#;

    let mut engine = BoneDryEngine::new();
    let res = engine
        .eval_script(script, false, &[], Some(&out_dir))
        .expect("non-strict eval should return lint report and render PNG");

    let lint = res.lint.expect("expected swept collision lint report");
    assert!(
        lint.issues.iter().any(|i| i.code == "SWEPT_INTERPENETRATION"),
        "expected SWEPT_INTERPENETRATION, got: {}",
        lint.format_compact()
    );
    assert!(!lint.collisions.is_empty());

    // Strict mode must reject and roll back!
    let strict_err = engine.eval_script(script, true, &[], Some(&out_dir));
    assert!(strict_err.is_err());

    let png = fs::read(out_dir.join("collision_8f.png")).unwrap();
    assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

    let _ = fs::remove_dir_all(&out_dir);
}

#[test]
fn pufferlib_addon_and_trained_policy_rollout_telemetry_sheet() {
    let out_dir = temp_dir("puffer_balance");
    let mut engine = BoneDryEngine::new();

    // 1. Export PufferLib C-ABI wrapper (.puffer.py) + MuJoCo MJCF from humanoid_balance_rig
    let gen_script = r#"rig = humanoid_balance_rig("walker")"#;
    let puffer_py = out_dir.join("walker.puffer.py");
    let mjcf = out_dir.join("walker.mjcf");
    engine
        .eval_script(gen_script, false, &[puffer_py.clone(), mjcf.clone()], None)
        .expect("puffer + mjcf export should succeed");
    let py_txt = fs::read_to_string(&puffer_py).unwrap();
    assert!(py_txt.contains("BoneDryBalancePufferEnv"));
    assert!(py_txt.contains("bonedry_puffer_vec_step"));
    let mj_txt = fs::read_to_string(&mjcf).unwrap();
    assert!(mj_txt.contains("<mujoco"));

    // 2. Roll out the trained PPO policy (.bdpol.json) natively in Rust and export GLB + 12-frame telemetry PNG
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let pol_path = repo_root.join("examples/policies/balance_ppo.bdpol.json");
    let script = format!(
        "rig = humanoid_balance_rig(\"balance_walker\")\nclip = rig | animate(name=\"push_recovery\", duration=8.0, fps=30, loop=false) | policy_rollout(\"{}\", seed=42, shove_scale=0.65, label=\"4 Hits\") | lint(swept_collision=false, ldlj=false)",
        pol_path.display().to_string().replace('\\', "/")
    );
    let out_glb = out_dir.join("balance.glb");
    let out_png = out_dir.join("balance.telemetry.png");
    let eval = engine
        .eval_script(&script, false, &[out_glb.clone(), out_png.clone()], None)
        .expect("pure-Rust policy_rollout should succeed");
    assert!(eval.clip_frames.unwrap_or(0) >= 200, "trained PPO policy should survive shoves");
    let glb_bytes = fs::read(&out_glb).unwrap();
    assert_eq!(&glb_bytes[0..4], b"glTF");
    let png_bytes = fs::read(&out_png).unwrap();
    assert_eq!(&png_bytes[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

    let _ = fs::remove_dir_all(&out_dir);
}

#[test]
fn ablation_ergonomics_world_loop_connect_and_auto_continuous_gear() {
    let mut engine = BoneDryEngine::new();

    // 1. World-pin loop_connect(..., at=(0.24, 0, 0.24)) + auto-continuous 0->360 spin + strict lint
    let four_bar = r#"
asm = assembly()
  | part_box("ground", size=(0.30, 0.04, 0.04), at=(0.12, 0, 0.02))
  | part_box("crank", size=(0.025, 0.025, 0.10), at=(0, 0, 0.09))
  | part_box("rocker", size=(0.025, 0.025, 0.20), at=(0.24, 0, 0.14))
  | part_box("coupler", size=(0.26, 0.025, 0.025), at=(0.12, 0, 0.19), rot=(0, -22.62, 0))
rig = asm
  | rig_from_parts(root="ground", name="fb_world_pin")
  | joint("j_crank", parent="ground", child="crank", type="hinge", anchor=(0, 0, 0.04), axis=(0, 1, 0))
  | joint("j_coupler", parent="crank", child="coupler", type="hinge", anchor=(0, 0, 0.14), axis=(0, 1, 0))
  | joint("j_rocker", parent="ground", child="rocker", type="hinge", anchor=(0.24, 0, 0.04), axis=(0, 1, 0))
  | loop_connect("pin_c", a="coupler", b="rocker", at=(0.24, 0, 0.24))
clip = rig
  | animate("cycle", duration=2.0, fps=30, loop=true)
  | actuate("j_crank", from=0, to=360)
  | lint(swept_collision=false)
"#;
    let res = engine
        .eval_script(four_bar, true, &[], None)
        .expect("world-pin loop_connect + auto-continuous 4-bar should pass --strict");
    assert!(res.lint.is_none(), "expected 0-token clean lint, got {:?}", res.lint);

    // 2. Gear-coupled meshing gears + animate by rig.name must pass --strict WITHOUT disabling swept_collision!
    let gearbox = r#"
asm = assembly()
  | part_box("base", size=(0.20, 0.12, 0.02), at=(0.04, 0, 0.01))
  | part_gear("drive_gear", teeth=24, module=0.004, thickness=0.02, at=(0, 0, 0.03))
  | part_gear("pinion_gear", teeth=12, module=0.004, thickness=0.02, at=(0.072, 0, 0.03))
rig = asm
  | rig_from_parts(root="base", name="mesh_gb")
  | joint("j_drive", parent="base", child="drive_gear", type="hinge", anchor=(0, 0, 0.03), axis=(0, 0, 1))
  | joint("j_pinion", parent="base", child="pinion_gear", type="hinge", anchor=(0.072, 0, 0.03), axis=(0, 0, 1))
  | gear_couple("g", master="j_drive", slave="j_pinion", ratio=-2.0)
clip = animate("mesh_gb", duration=2.0, fps=30, loop=true)
  | actuate("j_drive", from=0, to=360, ease="linear")
"#;
    let res2 = engine
        .eval_script(gearbox, true, &[], None)
        .expect("gear_couple + animate by rig name should pass --strict with swept_collision=true");
    assert!(res2.lint.is_none(), "expected 0-token clean lint, got {:?}", res2.lint);
}
