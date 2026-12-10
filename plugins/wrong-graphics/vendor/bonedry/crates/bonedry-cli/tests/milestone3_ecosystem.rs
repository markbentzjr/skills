use bonedry_bind::{bind_rigid_assembly, PartInput};
use bonedry_cli::BoneDryEngine;
use bonedry_core::{Axis, Transform, TriMesh, Vec3};
use bonedry_export::export_glb_bytes;
use std::sync::Arc;

#[test]
fn forma_multipart_glb_virtual_fs_ingestion_and_actuation() {
    // Synthesize a Forma-style multi-part .glb assembly (base + beveled arm + gear)
    let parts = vec![
        PartInput {
            name: "forma_base".into(),
            mesh: Arc::new(TriMesh::make_box("forma_base", 0.30, 0.20, 0.05)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.025)),
            tags: Vec::new(),
        },
        PartInput {
            name: "forma_rotor".into(),
            mesh: Arc::new(TriMesh::make_gear("forma_rotor", 20, 0.006, 0.02)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.08)),
            tags: Vec::new(),
        },
        PartInput {
            name: "forma_shaft".into(),
            mesh: Arc::new(TriMesh::make_cylinder("forma_shaft", 0.02, 0.14, 24, Axis::Z)),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.12)),
            tags: Vec::new(),
        },
    ];
    let src_rig = bind_rigid_assembly("forma_src", &parts, Some("forma_base"), 2700.0).unwrap();
    let forma_glb = export_glb_bytes(&src_rig, None).unwrap();

    // Mount into in-memory engine (exact WASM code path!) and rig + animate + export
    let mut engine = BoneDryEngine::new_in_memory();
    engine.mount_file("forma_assembly.glb", forma_glb);

    let script = r#"
units("m")
asm = load("forma_assembly.glb")
rig = asm
  | rig_from_parts(root="forma_base", name="forma_rigged")
  | joint("spin", parent="forma_base", child="forma_rotor", type="hinge", anchor=(0,0,0.08), axis=(0,0,1))
  | joint("cap", parent="forma_rotor", child="forma_shaft", type="fixed", anchor=(0,0,0.08))
  | auto_inertia(density=2700)
clip = animate(rig, duration=1.5, fps=30, loop=true, name="spin_clip")
  | actuate("spin", from=0, to=360, continuous=true)
export(rig, clip, out=["out.png", "out.glb", "out.mjcf", "out.urdf", "out.usda"])
"#;

    let res = engine.eval_script(script, false, &[], None).unwrap();
    assert_eq!(res.links, 3);
    assert_eq!(res.joints, 2);
    let arts = engine.take_captured_outputs();
    assert_eq!(arts.len(), 6); // png, glb, mjcf, urdf, urdf loss report, usda
    assert!(arts.iter().any(|a| a.path.to_string_lossy().ends_with(".png") && a.bytes.starts_with(&[137, 80, 78, 71])));
    assert!(arts.iter().any(|a| a.path.to_string_lossy().ends_with(".usda")));
}

#[test]
fn rootcause_tree_rig_periodic_wind_sway_clean_loop_and_exports() {
    let mut engine = BoneDryEngine::new_in_memory();
    let script = r#"
units("m")
oak = tree_rig("oak", res=32, stiffness=0.55, cor=true, mode="cor")
breeze = animate(oak, duration=2.0, fps=30, loop=true, name="wind_breeze")
  | wind_sway(dir=(1, 0.3, 0), speed=5.0, gust_hz=1.0, stiffness=1.2)
  | lint(swept_collision=false, skin_collapse=true, loop_closure=true)
export(oak, breeze, out=["oak.png", "oak.glb", "oak.usda", "oak.ue.glb", "oak.godot.glb", "oak.unity.glb"])
"#;

    let res = engine.eval_script(script, false, &[], None).unwrap();
    assert_eq!(res.links, 9);
    assert!(res.clip_frames.unwrap_or(0) == 61);
    if let Some(ref lint) = res.lint {
        assert!(
            !lint.issues.iter().any(|i| matches!(
                i.code.as_str(),
                "LOOP_CLOSURE" | "SKIN_COLLAPSE" | "SKIN_WEIGHT_SUM" | "QUAT_HEMISPHERE_FLIP"
            )),
            "rootcause wind sway failed lint:\n{}",
            lint.format_compact()
        );
    }
    let arts = engine.take_captured_outputs();
    assert!(arts.len() >= 6);
}
