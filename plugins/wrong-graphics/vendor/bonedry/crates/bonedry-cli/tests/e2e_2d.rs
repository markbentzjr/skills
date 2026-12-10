use bonedry_cli::mcp::handle_tool_call;
use bonedry_cli::BoneDryEngine;
use serde_json::json;
use std::path::PathBuf;

#[test]
fn e2e_2d_all_examples_strict_and_all_exporters() {
    let example_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    for fname in [
        "2d_four_bar.bd",
        "2d_biped_walk.bd",
        "2d_ragdoll_physics.bd",
        "2d_ik_arm.bd",
        "2d_car_suspension.bd",
    ] {
        let code = std::fs::read_to_string(example_dir.join(fname))
            .unwrap_or_else(|e| panic!("failed to read {fname}: {e}"));
        let mut eng = BoneDryEngine::new_in_memory();
        let outs = vec![
            PathBuf::from("out.png"),
            PathBuf::from("out.spritesheet.png"),
            PathBuf::from("out.svg"),
            PathBuf::from("out.anim.svg"),
            PathBuf::from("out.bd2d.json"),
            PathBuf::from("out.spine.json"),
            PathBuf::from("out.godot2d.tscn"),
            PathBuf::from("out.unity2d.json"),
            PathBuf::from("out.puffer2d.py"),
            PathBuf::from("out.glb"),
        ];
        let eval_res = eng
            .eval_script(&code, true, &outs, Some(&example_dir))
            .unwrap_or_else(|e| panic!("{fname} failed strict eval: {e}"));
        assert!(eval_res.links > 0, "{fname} produced 0 links");
        assert!(eval_res.clip_frames.unwrap_or(0) > 10, "{fname} produced too few frames");

        let arts = eng.take_captured_outputs();
        // 10 requested + 1 companion .atlas.json = 11 artifacts!
        assert_eq!(arts.len(), 11, "{fname}: expected 11 artifacts, got {}", arts.len());

        let find_art = |suffix: &str| {
            arts.iter()
                .find(|a| a.path.file_name().and_then(|s| s.to_str()) == Some(suffix))
                .unwrap_or_else(|| panic!("{fname}: missing exported artifact '{suffix}'"))
        };

        // Validate PNG magic bytes
        let png = find_art("out.png");
        assert_eq!(&png.bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

        // Validate RGBA spritesheet + companion atlas
        let ss = find_art("out.spritesheet.png");
        assert_eq!(&ss.bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        let atlas = find_art("out.atlas.json");
        let atlas_v: serde_json::Value = serde_json::from_slice(&atlas.bytes).unwrap();
        assert_eq!(atlas_v["format"], "bonedry-spritesheet-v1");

        // Validate SVG & animated SVG
        let svg = std::str::from_utf8(&find_art("out.svg").bytes).unwrap();
        assert!(svg.contains("<svg") && svg.contains("<polygon"));
        let asvg = std::str::from_utf8(&find_art("out.anim.svg").bytes).unwrap();
        assert!(asvg.contains("<animateTransform"));

        // Validate Spine 4.2 JSON
        let spine_v: serde_json::Value = serde_json::from_slice(&find_art("out.spine.json").bytes).unwrap();
        assert_eq!(spine_v["skeleton"]["spine"], "4.2.00");
        assert!(!spine_v["bones"].as_array().unwrap().is_empty());

        // Validate Godot 4 2D .tscn
        let tscn = std::str::from_utf8(&find_art("out.godot2d.tscn").bytes).unwrap();
        assert!(tscn.contains("type=\"Skeleton2D\"") && tscn.contains("type=\"Bone2D\""));

        // Validate Unity 2D JSON
        let u2d: serde_json::Value = serde_json::from_slice(&find_art("out.unity2d.json").bytes).unwrap();
        assert_eq!(u2d["engine"], "Unity2D");

        // Validate PufferLib 2D .puffer2d.py
        let p2d = std::str::from_utf8(&find_art("out.puffer2d.py").bytes).unwrap();
        assert!(p2d.contains("class BoneDry2DPufferEnv") && p2d.contains("bonedry_puffer_rig2d_new"));

        // Validate 2D -> 3D .glb magic header ("glTF")
        let glb = find_art("out.glb");
        assert_eq!(&glb.bytes[..4], b"glTF");
    }
}

#[test]
fn e2e_2d_svg_import_skinning_bridge_and_mcp() {
    let mut eng = BoneDryEngine::new_in_memory();
    let sample_svg = r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 200 200">
      <rect id="body_panel" x="40" y="60" width="120" height="40" fill="#4488dd" stroke="#112233" stroke-width="2"/>
      <circle id="wheel_icon" cx="100" cy="140" r="24" fill="#ee5533"/>
    </svg>"##;
    eng.mount_file("hero.svg", sample_svg.as_bytes().to_vec());

    // 1. Load SVG via `load("hero.svg")` auto-detection, bind skin, animate, and inspect via MCP!
    let res = handle_tool_call(
        &mut eng,
        &json!({
            "name": "eval",
            "arguments": {
                "code": r#"
                    art = load("hero.svg", ppu=100, refine=0.08)
                    rig = skeleton_2d("svg_char")
                      | bone("root", head=(0.4, 1.2), tail=(1.0, 1.2))
                      | bone("tip", parent="root", head=(1.0, 1.2), tail=(1.6, 1.2))
                      | bind_skin_2d(mesh="body_panel", method="geodesic", res=32, mode="cor")
                    clip = rig | animate(name="wave", duration=1.0, fps=20, loop=true)
                      | actuate("j_tip", from=-25, to=25)
                      | lint(swept_collision=false, skin_fold=true)
                "#,
                "strict": true,
                "out": ["svg_wave.spine.json", "svg_wave.png"]
            }
        }),
    )
    .expect("MCP eval on SVG 2D skinning should succeed");
    assert!(!res["isError"].as_bool().unwrap_or(false));

    let insp = eng.inspect_json();
    assert_eq!(insp["domain"], "2d");
    assert_eq!(insp["rig"]["skinned_meshes"], 1);

    // 2. Test 2D -> 3D extrusion bridge & 3D -> 2D projection bridge
    let bridge_res = eng
        .eval_script(
            r#"
            rig2 = biped_2d("hero")
            rig3 = rig2 | extrude_3d(depth=0.06)
            rig2_again = rig3 | project_2d(plane="xz")
            "#,
            false,
            &[PathBuf::from("roundtrip.bd2d.json")],
            None,
        )
        .expect("2D <-> 3D bridge should succeed");
    assert!(bridge_res.links >= 10);
}

#[test]
fn e2e_2d_improvements_svg_arcs_spine_godot_anim_svg_and_multi_ik() {
    // 1. SVG elliptical arc (A), smooth cubic (S), smooth quad (T), and <g> style inheritance
    let mut eng = BoneDryEngine::new_in_memory();
    let fancy_svg = r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 200 200">
      <g fill="#22aa66" stroke="#112233" stroke-width="2">
        <path id="arch_part" d="M 40 120 A 40 40 0 0 1 120 120 L 120 150 L 40 150 Z"/>
        <path id="smooth_blob" d="M 130 60 C 140 30, 170 30, 180 60 S 170 110, 150 100 Q 130 95, 130 80 T 130 60 Z"/>
      </g>
    </svg>"##;
    eng.mount_file("fancy.svg", fancy_svg.as_bytes().to_vec());

    let svg_res = eng
        .eval_script(
            r#"
            art = load_svg("fancy.svg", ppu=100, refine=0.08)
            rig = skeleton_2d("arch_char")
              | bone("root", head=(0.4, 0.6), tail=(0.8, 0.6))
              | bone("arm", parent="root", head=(0.8, 0.6), tail=(1.2, 0.6))
              | ik_constraint_2d("arm_ik", bones=["root", "arm"], solver="2bone", bend="ccw")
              | bind_skin_2d(mesh="arch_part", method="geodesic", res=24, mode="cor")
            clip = rig | animate(name="flex", duration=1.0, fps=15, loop=true)
              | actuate("j_arm", from=-20, to=20)
              | lint(swept_collision=false)
            "#,
            true,
            &[
                PathBuf::from("arch.spine.json"),
                PathBuf::from("arch.godot2d.tscn"),
                PathBuf::from("arch.anim.svg"),
            ],
            None,
        )
        .expect("SVG arc/S/T + Spine/Godot/AnimSVG export should pass strict");
    assert_eq!(svg_res.links, 2);

    let arts = eng.take_captured_outputs();
    let get = |name: &str| {
        arts.iter()
            .find(|a| a.path.file_name().and_then(|s| s.to_str()) == Some(name))
            .unwrap()
    };

    // Spine 4.2 dedicated IK target bone + animated translate track
    let spine: serde_json::Value = serde_json::from_slice(&get("arch.spine.json").bytes).unwrap();
    assert_eq!(spine["ik"][0]["target"], "ik_target_arm_ik");
    assert!(spine["bones"]
        .as_array()
        .unwrap()
        .iter()
        .any(|b| b["name"] == "ik_target_arm_ik"));
    assert!(spine["animations"]["flex"]["bones"]["ik_target_arm_ik"]["translate"].is_array());

    // Godot 4 2D weighted Polygon2D + SkeletonModificationStack2D
    let tscn = std::str::from_utf8(&get("arch.godot2d.tscn").bytes).unwrap();
    assert!(tscn.contains("SkeletonModificationStack2D"));
    assert!(tscn.contains("SkeletonModification2DTwoBoneIK"));
    assert!(tscn.contains("skeleton = NodePath(\"../Skeleton2D\")"));
    assert!(tscn.contains("bones = ["));

    // Animated SVG deforms SkinnedMesh2D via <animate attributeName="points"
    let asvg = std::str::from_utf8(&get("arch.anim.svg").bytes).unwrap();
    assert!(asvg.contains("<animate attributeName=\"points\""));

    // 2. Simultaneous multi-effector chained ik_track(...) | ik_track(...)
    let multi_ik = eng
        .eval_script(
            r#"
            rig = biped_2d("dual_ik", height=1.75)
            clip = rig | animate(name="dual_reach", duration=1.0, fps=20, loop=true)
              | ik_track("forearm_L", tip=(0.24, 0.0), path=[(0.35, 1.35), (0.45, 1.55), (0.35, 1.35)])
              | ik_track("forearm_R", tip=(0.24, 0.0), path=[(0.25, 1.15), (0.40, 1.25), (0.25, 1.15)])
              | lint(swept_collision=false)
            "#,
            true,
            &[PathBuf::from("dual_ik.png")],
            None,
        )
        .expect("simultaneous multi-effector 2D ik_track should succeed");
    assert!(multi_ik.clip_frames.unwrap_or(0) >= 20);
    let _ = eng.take_captured_outputs();

    // 3. Verify all 7 2D examples are 0-token-when-clean (including SVG character & trained 2D RL policy + .telemetry.png)
    let example_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    for clean_ex in [
        "2d_four_bar.bd",
        "2d_biped_walk.bd",
        "2d_ragdoll_physics.bd",
        "2d_ik_arm.bd",
        "2d_car_suspension.bd",
        "2d_svg_character.bd",
        "2d_arm_rl.bd",
    ] {
        let code = std::fs::read_to_string(example_dir.join(clean_ex)).unwrap();
        let outs = if clean_ex == "2d_arm_rl.bd" {
            vec![PathBuf::from("arm_rl.telemetry.png")]
        } else {
            vec![]
        };
        let res = eng
            .eval_script(&code, true, &outs, Some(&example_dir))
            .unwrap_or_else(|e| panic!("{clean_ex} strict eval failed: {e}"));
        assert!(
            res.lint.is_none(),
            "{clean_ex} expected 0-token clean lint, got {:?}",
            res.lint
        );
        if clean_ex == "2d_arm_rl.bd" {
            let t_arts = eng.take_captured_outputs();
            assert_eq!(t_arts.len(), 1);
            assert_eq!(&t_arts[0].bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        }
    }

    // 4. Verify 3D + 2D XPBD cloth exports (.usda timeSamples, .glb morphs, .spine.json deform, .godot2d.tscn polygon, .anim.svg)
    let code_2d_cloth = std::fs::read_to_string(example_dir.join("2d_biped_walk.bd")).unwrap();
    let _ = eng
        .eval_script(
            &code_2d_cloth,
            true,
            &[
                PathBuf::from("walk_cloth.spine.json"),
                PathBuf::from("walk_cloth.godot2d.tscn"),
                PathBuf::from("walk_cloth.anim.svg"),
            ],
            Some(&example_dir),
        )
        .expect("2D cloth walk export should pass strict");
    let c2_arts = eng.take_captured_outputs();
    let spine_2d = std::str::from_utf8(&c2_arts[0].bytes).unwrap();
    assert!(spine_2d.contains("slot_cloth_cape") && spine_2d.contains("\"deform\""));
    let godot_2d = std::str::from_utf8(&c2_arts[1].bytes).unwrap();
    assert!(godot_2d.contains("cloth_cape") && godot_2d.contains("cloth_cape:polygon"));
    let asvg_2d = std::str::from_utf8(&c2_arts[2].bytes).unwrap();
    assert!(asvg_2d.contains("id=\"cloth_cape\"") && asvg_2d.contains("attributeName=\"points\""));

    let code_3d_cloth = std::fs::read_to_string(example_dir.join("3d_biped_cloth_cape.bd")).unwrap();
    let res_3d = eng
        .eval_script(
            &code_3d_cloth,
            true,
            &[
                PathBuf::from("cloth3d.usda"),
                PathBuf::from("cloth3d.glb"),
                PathBuf::from("cloth3d.png"),
            ],
            Some(&example_dir),
        )
        .expect("3D cloth walk export should pass strict");
    assert!(
        res_3d.lint.as_ref().is_none_or(|l| !l.has_errors()),
        "3d_biped_cloth_cape.bd expected zero strict errors, got {:?}",
        res_3d.lint
    );
    let c3_arts = eng.take_captured_outputs();
    let usda = std::str::from_utf8(&c3_arts[0].bytes).unwrap();
    assert!(usda.contains("def Mesh \"cloth_cape\"") && usda.contains("points.timeSamples"));
    assert_eq!(&c3_arts[1].bytes[..4], b"glTF");
    assert_eq!(&c3_arts[2].bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
}
