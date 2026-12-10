use bonedry_cli::BoneDryEngine;
use std::path::{Path, PathBuf};

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn parse_glb_json(glb: &[u8]) -> serde_json::Value {
    assert!(glb.len() > 20 && &glb[0..4] == b"glTF");
    let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    serde_json::from_slice(&glb[20..20 + json_len]).expect("valid glTF JSON chunk")
}

#[test]
fn gamedev_2d_character_pack_multiclip_exports() {
    let script = std::fs::read_to_string(repo_root().join("examples/gamedev_2d_character_pack.bd"))
        .expect("read gamedev_2d_character_pack.bd");
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let outs = vec![
        PathBuf::from("hero.spine.json"),
        PathBuf::from("hero.godot2d.tscn"),
        PathBuf::from("hero.unity2d.json"),
        PathBuf::from("hero.png"),
        PathBuf::from("hero.anim.svg"),
    ];
    let out = engine
        .eval_script(&script, true, &outs, None)
        .expect("strict eval gamedev_2d_character_pack.bd");
    assert!(out.links >= 13);

    let arts = engine.take_captured_outputs();
    assert_eq!(arts.len(), 5);

    let find_art = |suffix: &str| -> &[u8] {
        &arts
            .iter()
            .find(|a| a.path.to_string_lossy().ends_with(suffix))
            .unwrap_or_else(|| panic!("missing artifact ending with '{suffix}'"))
            .bytes
    };

    // 1. Spine 4.2 JSON: 4 animations, socket bone, events, slot swap, cloth deform
    let spine_bytes = find_art(".spine.json");
    let spine: serde_json::Value = serde_json::from_slice(spine_bytes).unwrap();
    let anims = spine["animations"].as_object().unwrap();
    assert_eq!(anims.len(), 4, "expected 4 packed clips in Spine JSON");
    for clip_name in ["slash_attack", "idle", "walk", "run"] {
        assert!(anims.contains_key(clip_name), "missing Spine clip '{clip_name}'");
    }
    assert!(
        spine["bones"]
            .as_array()
            .unwrap()
            .iter()
            .any(|b| b["name"] == "socket_weapon_R"),
        "missing socket_weapon_R bone in Spine JSON"
    );
    assert!(
        spine["events"].as_object().map(|m| !m.is_empty()).unwrap_or(false),
        "expected Spine event definitions"
    );
    assert!(
        anims["slash_attack"]["events"].as_array().map(|a| !a.is_empty()).unwrap_or(false),
        "expected slash_attack events timeline in Spine JSON"
    );
    assert!(
        anims["slash_attack"]["slots"]["slot_head"]["attachment"]
            .as_array()
            .map(|a| !a.is_empty())
            .unwrap_or(false),
        "expected slot_head attachment swap timeline in Spine JSON"
    );

    // 2. Godot 4 2D scene: 4 Animation sub-resources, Marker2D socket, Area2D hitbox, method call event track
    let godot = String::from_utf8(find_art(".godot2d.tscn").to_vec()).unwrap();
    assert!(godot.contains("type=\"Marker2D\""), "expected Marker2D socket in Godot 2D");
    assert!(godot.contains("name=\"socket_weapon_R\""), "expected socket_weapon_R in Godot 2D");
    assert!(godot.contains("type=\"Area2D\""), "expected Area2D hitbox in Godot 2D");
    assert!(godot.contains("monitoring"), "expected Area2D monitoring track in Godot 2D");
    assert!(godot.contains("on_bonedry_event"), "expected on_bonedry_event method track in Godot 2D");
    assert!(godot.contains("\"slash_attack\": SubResource("));
    assert!(godot.contains("\"idle\": SubResource("));
    assert!(godot.contains("\"walk\": SubResource("));
    assert!(godot.contains("\"run\": SubResource("));

    // 3. Unity 2D JSON: sockets + 4 clips
    let unity: serde_json::Value = serde_json::from_slice(find_art(".unity2d.json")).unwrap();
    assert_eq!(unity["clips"].as_array().unwrap().len(), 4);
    assert_eq!(unity["sockets"].as_array().unwrap().len(), 1);

    // 4. PNG & anim.svg non-empty
    assert!(find_art(".png").len() > 4000);
    assert!(find_art(".anim.svg").len() > 2000);
}

#[test]
fn gamedev_3d_combat_hero_multiclip_glb_and_usda() {
    let script = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_combat_hero.bd"))
        .expect("read gamedev_3d_combat_hero.bd");
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let outs = vec![
        PathBuf::from("hero3d.glb"),
        PathBuf::from("hero3d.usda"),
        PathBuf::from("hero3d.png"),
    ];
    let _out = engine
        .eval_script(&script, true, &outs, None)
        .expect("strict eval gamedev_3d_combat_hero.bd");

    let arts = engine.take_captured_outputs();
    let glb_bytes = &arts
        .iter()
        .find(|a| a.path.to_string_lossy().ends_with(".glb"))
        .unwrap()
        .bytes;
    let gltf = parse_glb_json(glb_bytes);

    let anims = gltf["animations"].as_array().unwrap();
    assert_eq!(anims.len(), 3, "expected 3 packed clips in 3D GLB");
    let names: Vec<&str> = anims.iter().map(|a| a["name"].as_str().unwrap()).collect();
    assert_eq!(names, vec!["run_slash", "idle", "hit_react"]);

    assert!(
        gltf["nodes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|n| n["name"] == "SOCKET_weapon_R"),
        "expected SOCKET_weapon_R node in 3D GLB"
    );
    let extras = &anims[0]["extras"]["bonedry"];
    assert!(extras["events"].as_array().map(|a| !a.is_empty()).unwrap_or(false));
    assert!(extras["hitboxes"].as_array().map(|a| !a.is_empty()).unwrap_or(false));

    let png_bytes = &arts
        .iter()
        .find(|a| a.path.to_string_lossy().ends_with(".png"))
        .unwrap()
        .bytes;
    assert!(png_bytes.len() > 4000);
}

#[test]
fn gamedev_props_ropes_mirror_and_root_motion() {
    // 1. 2D rope bridge
    let bridge = std::fs::read_to_string(repo_root().join("examples/gamedev_2d_rope_bridge.bd"))
        .expect("read gamedev_2d_rope_bridge.bd");
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let res = engine
        .eval_script(&bridge, true, &[PathBuf::from("bridge.png")], None)
        .expect("eval 2D rope bridge");
    assert_eq!(res.links, 12); // anchor_a + 10 segs + anchor_b

    // 2. 3D props (chest, door, rope_3d) + mirror_clip + root_motion
    let script_3d = r#"
chest = prop_chest("loot_chest")
door  = prop_door("tavern_door")
rope  = rope_3d("chain", from=(0, 0, 2.0), to=(1.2, 0, 2.0), segments=6, pin_end=true)

rig = biped_rig("hero", res=24, cor=false)
slash_r = rig | animate(name="slash_r", duration=0.6, fps=30, loop=false) | swing_attack(arm="right")
slash_l = slash_r | mirror_clip(name="slash_l")
run_ip  = rig | animate(name="run_ip", duration=0.7, fps=30, loop=true) | run_cycle(speed=3.0) | root_motion("in_place")
pack    = pack_clips([slash_r, slash_l, run_ip]) | lint(swept_collision=false)
"#;
    let mut eng3 = BoneDryEngine::new();
    eng3.memory_only = true;
    eng3.eval_script(script_3d, true, &[PathBuf::from("pack3d.glb")], None)
        .expect("eval 3D props + mirror + root_motion");
    let arts = eng3.take_captured_outputs();
    let gltf = parse_glb_json(&arts[0].bytes);
    assert_eq!(gltf["animations"].as_array().unwrap().len(), 3);
    assert_eq!(
        gltf["animations"][2]["extras"]["bonedry"]["root_motion"],
        "in_place"
    );

    // 3. 2D props (chest_2d, sign) + mirror_clip + root_motion
    let script_2d = r#"
c = prop_chest_2d("chest2")
s = prop_sign("inn_sign")
hero = biped_2d("h", height=1.7)
sr = hero | animate(name="sr", duration=0.6, fps=30, loop=false) | swing_attack(arm="right")
sl = sr | mirror_clip(name="sl")
ri = hero | animate(name="ri", duration=0.7, fps=30, loop=true) | run_cycle(speed=3.2) | root_motion("extract")
p = pack_clips([sr, sl, ri]) | lint(swept_collision=false)
"#;
    let mut eng2 = BoneDryEngine::new();
    eng2.memory_only = true;
    eng2.eval_script(script_2d, true, &[PathBuf::from("pack2d.spine.json")], None)
        .expect("eval 2D props + mirror + root_motion");
    let arts2 = eng2.take_captured_outputs();
    let spine: serde_json::Value = serde_json::from_slice(&arts2[0].bytes).unwrap();
    assert_eq!(spine["animations"].as_object().unwrap().len(), 3);
}

#[test]
fn gamedev_equipped_weapons_state_machines_and_godot3d_tscn() {
    // 1. 3D Equipped Knight + State Machine -> .glb, .godot.tscn, .unity.glb (+ avatar), .ue.glb (+ retarget map), .png
    let script3 = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_knight_equipped.bd"))
        .expect("read gamedev_3d_knight_equipped.bd");
    let mut eng3 = BoneDryEngine::new();
    eng3.memory_only = true;
    let outs3 = vec![
        PathBuf::from("knight.glb"),
        PathBuf::from("knight.godot.tscn"),
        PathBuf::from("knight.unity.glb"),
        PathBuf::from("knight.ue.glb"),
        PathBuf::from("knight.png"),
    ];
    eng3.eval_script(&script3, true, &outs3, None)
        .expect("strict eval gamedev_3d_knight_equipped.bd");
    let arts3 = eng3.take_captured_outputs();

    let find3 = |suffix: &str| -> &[u8] {
        &arts3
            .iter()
            .find(|a| a.path.to_string_lossy().ends_with(suffix))
            .unwrap_or_else(|| panic!("missing 3D artifact ending with '{suffix}'"))
            .bytes
    };

    let gltf = parse_glb_json(find3("knight.glb"));
    assert_eq!(gltf["animations"].as_array().unwrap().len(), 5, "expected 5 packed clips");
    assert!(
        gltf["nodes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|n| n["name"] == "PROP_greatsword"),
        "expected equipped PROP_greatsword node in 3D GLB"
    );

    let tscn3 = String::from_utf8(find3(".godot.tscn").to_vec()).unwrap();
    assert!(tscn3.contains("AnimationNodeStateMachine"));
    assert!(tscn3.contains("type=\"AnimationTree\""));
    assert!(tscn3.contains("type=\"BoneAttachment3D\""));
    assert!(tscn3.contains("type=\"Marker3D\""));
    assert!(tscn3.contains("type=\"Area3D\""));
    assert!(tscn3.contains("attack_pressed"));

    let unity_av: serde_json::Value = serde_json::from_slice(find3(".unity_avatar.json")).unwrap();
    assert_eq!(unity_av["animator_state_machine"]["name"], "KnightSM");
    assert_eq!(unity_av["animator_state_machine"]["states"].as_array().unwrap().len(), 5);

    let ue_map: serde_json::Value = serde_json::from_slice(find3(".ue_retarget_map.json")).unwrap();
    assert_eq!(ue_map["state_machine"]["name"], "KnightSM");
    assert!(ue_map["sockets"].as_array().unwrap().iter().any(|s| s == "SOCKET_weapon_R"));

    // 2. 2D Equipped Knight + State Machine -> .godot2d.tscn, .unity2d.json, .png
    let script2 = std::fs::read_to_string(repo_root().join("examples/gamedev_2d_knight_equipped.bd"))
        .expect("read gamedev_2d_knight_equipped.bd");
    let mut eng2 = BoneDryEngine::new();
    eng2.memory_only = true;
    eng2.eval_script(
        &script2,
        true,
        &[
            PathBuf::from("k2d.godot2d.tscn"),
            PathBuf::from("k2d.unity2d.json"),
            PathBuf::from("k2d.png"),
        ],
        None,
    )
    .expect("strict eval gamedev_2d_knight_equipped.bd");
    let arts2 = eng2.take_captured_outputs();
    let tscn2 = String::from_utf8(
        arts2
            .iter()
            .find(|a| a.path.to_string_lossy().ends_with(".godot2d.tscn"))
            .unwrap()
            .bytes
            .clone(),
    )
    .unwrap();
    assert!(tscn2.contains("AnimationNodeStateMachine"));
    assert!(tscn2.contains("type=\"AnimationTree\""));
    let u2d: serde_json::Value = serde_json::from_slice(
        &arts2
            .iter()
            .find(|a| a.path.to_string_lossy().ends_with(".unity2d.json"))
            .unwrap()
            .bytes,
    )
    .unwrap();
    assert_eq!(u2d["stateMachine"]["name"], "Knight2DSM");
}

#[test]
fn gamedev_traversal_quadruped_and_retarget_roundtrip() {
    // 1. 3D Quadruped Wolf Gallop + Trot
    let wolf_src = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_quadruped_gallop.bd"))
        .expect("read gamedev_3d_quadruped_gallop.bd");
    let mut w_eng = BoneDryEngine::new();
    w_eng.memory_only = true;
    let w_out = w_eng
        .eval_script(&wolf_src, true, &[PathBuf::from("wolf.glb"), PathBuf::from("wolf.png")], None)
        .expect("strict eval gamedev_3d_quadruped_gallop.bd");
    assert_eq!(w_out.links, 15);
    let w_arts = w_eng.take_captured_outputs();
    let w_gltf = parse_glb_json(&w_arts[0].bytes);
    assert_eq!(w_gltf["animations"].as_array().unwrap().len(), 2);

    // 2. 8-way Strafe Pack + 3D->3D Chibi Retarget + 3D->2D Retarget + Animated GLB Roundtrip
    let retarget_src = r#"
tall = biped_rig("tall_hero", res=24, cor=false)
strafe8 = tall | animate(name="strafe", duration=0.8, fps=30, loop=true) | strafe_pack(speed=1.5, eight_way=true)
slash3 = tall | animate(name="slash3", duration=0.65, fps=30, loop=false) | swing_attack(arm="right")

chibi = biped_rig("chibi_hero", res=24, cor=false) | scale_rig(0.62)
chibi_slash = chibi | retarget(slash3, foot_lock=true, name="chibi_slash")

hero2d = biped_2d("side_hero", height=1.7)
hero2d_slash = hero2d | retarget(slash3, name="slash_from_3d") | lint(swept_collision=false)
"#;
    let mut r_eng = BoneDryEngine::new();
    r_eng.memory_only = true;
    r_eng
        .eval_script(retarget_src, true, &[PathBuf::from("retargeted_2d.png")], None)
        .expect("strict eval retarget 3D->3D and 3D->2D");

    // Export an animated 3D GLB, mount into VFS, load via `load_anim(...)`, and retarget onto a scaled rig!
    let mut src_eng = BoneDryEngine::new();
    src_eng.memory_only = true;
    src_eng
        .eval_script(
            r#"
rig = biped_rig("mocap_src", res=24, cor=false)
clip = rig | animate(name="mocap_slash", duration=0.6, fps=30, loop=false) | swing_attack(arm="right") | lint(swept_collision=false)
"#,
            true,
            &[PathBuf::from("mocap.glb")],
            None,
        )
        .expect("export mocap.glb");
    let mocap_glb = src_eng.take_captured_outputs().remove(0).bytes;

    let mut dst_eng = BoneDryEngine::new();
    dst_eng.memory_only = true;
    dst_eng.mount_file("mocap.glb", mocap_glb);
    dst_eng
        .eval_script(
            r#"
mocap = load_anim("mocap.glb", clip=0)
boss = biped_rig("boss", res=24, cor=false) | scale_rig(1.45)
boss_clip = boss | retarget(mocap, foot_lock=true, name="boss_slash") | lint(swept_collision=false)
"#,
            true,
            &[PathBuf::from("boss.glb")],
            None,
        )
        .expect("load_anim + retarget onto 1.45x boss rig");
    let boss_arts = dst_eng.take_captured_outputs();
    let boss_gltf = parse_glb_json(&boss_arts[0].bytes);
    assert_eq!(boss_gltf["animations"][0]["name"], "boss_slash");
}

#[test]
fn gamedev_foot_lock_custom_equip_ragdoll_death_pair_scene_and_facial() {
    // 1. Clean 3D Knight: custom assembly blade equip + cloth_hair + foot_lock + polish_motion + blink/lip_sync morphs
    let clean_src = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_clean_knight.bd"))
        .expect("read gamedev_3d_clean_knight.bd");
    let mut c_eng = BoneDryEngine::new();
    c_eng.memory_only = true;
    let c_out = c_eng
        .eval_script(&clean_src, true, &[PathBuf::from("clean.glb"), PathBuf::from("clean.png")], None)
        .expect("strict eval gamedev_3d_clean_knight.bd");
    assert!(
        c_out.lint.is_none(),
        "expected 0-token-when-clean lint after foot_lock + polish_motion, got: {:?}",
        c_out.lint
    );
    let c_arts = c_eng.take_captured_outputs();
    let c_gltf = parse_glb_json(&c_arts[0].bytes);
    assert!(
        c_gltf["nodes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|n| n["name"] == "PROP_forma_blade"),
        "expected custom-equipped PROP_forma_blade in GLB"
    );
    assert!(
        c_gltf["meshes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|m| m["extras"]["targetNames"] == serde_json::json!(["blink", "jaw_open", "smile"])),
        "expected glTF 2.0 facial morph targetNames [blink, jaw_open, smile]"
    );
    assert!(
        c_gltf["animations"][0]["channels"]
            .as_array()
            .unwrap()
            .iter()
            .any(|ch| ch["target"]["path"] == "weights"),
        "expected glTF weights animation channel for facial morphs"
    );

    // 2. 3D Two-Character Synced Duel (`pair_scene` + `ragdoll_death`)
    let duel3_src = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_duel_pair.bd"))
        .expect("read gamedev_3d_duel_pair.bd");
    let mut d3_eng = BoneDryEngine::new();
    d3_eng.memory_only = true;
    let d3_out = d3_eng
        .eval_script(&duel3_src, true, &[PathBuf::from("duel3.glb"), PathBuf::from("duel3.png")], None)
        .expect("strict eval gamedev_3d_duel_pair.bd");
    assert_eq!(d3_out.links, 32, "expected 16 + 16 merged links in 3D pair_scene");
    let d3_arts = d3_eng.take_captured_outputs();
    let d3_gltf = parse_glb_json(&d3_arts[0].bytes);
    let evs = d3_gltf["animations"][0]["extras"]["bonedry"]["events"]
        .as_array()
        .unwrap();
    assert!(
        evs.iter().any(|e| e["name"] == "b_sfx_ragdoll_collapse"),
        "expected synced b_sfx_ragdoll_collapse event in 3D pair_scene"
    );

    // 3. 2D Two-Character Synced Duel (`custom_katana` + `cloth_hair` + `lip_sync` + `blink_cycle` + `ragdoll_death` + `pair_scene`)
    let duel2_src = std::fs::read_to_string(repo_root().join("examples/gamedev_2d_duel_pair.bd"))
        .expect("read gamedev_2d_duel_pair.bd");
    let mut d2_eng = BoneDryEngine::new();
    d2_eng.memory_only = true;
    let d2_out = d2_eng
        .eval_script(
            &duel2_src,
            true,
            &[PathBuf::from("duel2.spine.json"), PathBuf::from("duel2.png")],
            None,
        )
        .expect("strict eval gamedev_2d_duel_pair.bd");
    assert_eq!(d2_out.links, 26, "expected 13 + 13 merged links in 2D pair_scene");
    let d2_arts = d2_eng.take_captured_outputs();
    let spine: serde_json::Value = serde_json::from_slice(&d2_arts[0].bytes).unwrap();
    let slots = spine["animations"]["hero_vs_enemy_2d"]["slots"].as_object().unwrap();
    assert!(slots.contains_key("a_slot_eyes"), "expected blink slot swap in 2D pair_scene");
    assert!(slots.contains_key("a_slot_mouth"), "expected lip_sync mouth viseme slot swap in 2D pair_scene");
}
