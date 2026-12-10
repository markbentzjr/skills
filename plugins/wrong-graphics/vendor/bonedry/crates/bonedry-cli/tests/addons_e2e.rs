use bonedry_cli::BoneDryEngine;
use bonedry_core::{TriMesh, Vec3};
use bonedry_ue::{mesh_to_ue5_cm, Ue5RetargetMap};
use bonedry_unity::{mesh_to_unity_lh_yup, UnityAvatarDescriptor};
use std::fs;
use std::path::PathBuf;

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("bonedry_addons_{tag}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn all_five_addons_registered_and_rigid_usd_physics_mjc_complete() {
    let out_dir = temp_dir("rigid_usd");
    let mut engine = BoneDryEngine::new();
    let ids: Vec<_> = engine.registry.manifests().iter().map(|m| m.id.as_str()).collect();
    for expected in [
        "bonedry-core",
        "bonedry-robotics",
        "bonedry-usd",
        "bonedry-ue",
        "bonedry-godot",
        "bonedry-unity",
    ] {
        assert!(ids.contains(&expected), "missing registered addon '{expected}'");
    }

    let script = r#"
units("m")
asm = assembly()
  | part_box("base", size=(0.40, 0.20, 0.05), at=(0.15, 0, -0.025))
  | part_box("arm", size=(0.05, 0.05, 0.30), at=(0, 0, 0.15))
  | part_gear("g1", teeth=20, module=0.005, thickness=0.02, at=(0, 0.10, 0.05), rot=(90, 0, 0))
  | part_gear("g2", teeth=10, module=0.005, thickness=0.02, at=(0.08, 0.10, 0.05), rot=(90, 0, 0))

rig = asm
  | rig_from_parts(root="base", name="isaac_robot")
  | joint("shoulder", parent="base", child="arm", type="hinge", anchor=(0,0,0), axis=(0,1,0), range=(-60, 60), damping=0.5, armature=0.02)
  | joint("j_g1", parent="base", child="g1", type="hinge", anchor=(0,0.10,0.05), axis=(0,1,0))
  | joint("j_g2", parent="base", child="g2", type="hinge", anchor=(0.08,0.10,0.05), axis=(0,1,0))
  | gear_couple("gear_2to1", master="j_g1", slave="j_g2", ratio=-2.0)
  | loop_connect("stay", a="base", anchor_a=(0.2,0,0), b="arm", anchor_b=(0,0,0.1))
  | tendon("cable", via=[("base", (0.15,0,0)), ("arm", (0,0,0.12))], stiffness=500)
  | contact_exclude("g1", "g2")
  | auto_inertia(density=2700)

clip = animate(rig, duration=1.0, fps=20, loop=true, name="act")
  | actuate("j_g1", from=0, to=90, cyclic=true)

export(rig, clip, out=["isaac_robot.usda", "isaac_robot.ue.usda"])
"#;

    engine
        .eval_script(script, false, &[], Some(&out_dir))
        .expect("rigid USD eval failed");

    // Verify Isaac Lab / Newton OpenUSD `.usda` (meters, UsdPhysics + mjcPhysics)
    let usda = fs::read_to_string(out_dir.join("isaac_robot.usda")).unwrap();
    assert!(usda.starts_with("#usda 1.0"));
    assert!(usda.contains("upAxis = \"Z\""));
    assert!(usda.contains("metersPerUnit = 1.000000"));
    assert!(usda.contains("PhysicsRigidBodyAPI"));
    assert!(usda.contains("PhysicsMassAPI"));
    assert!(usda.contains("PhysicsRevoluteJoint"));
    assert!(usda.contains("mjc:armature = 0.020000"));
    assert!(usda.contains("mjc:gearRatio = -2.000000"));
    assert!(usda.contains("mjc:tendon:viaBodies"));
    assert!(usda.contains("bonedry:isLoopClosure = true"));

    // Verify UE5 cm `.ue.usda` (`metersPerUnit = 0.01`)
    let ue_usda = fs::read_to_string(out_dir.join("isaac_robot.ue.usda")).unwrap();
    assert!(ue_usda.contains("metersPerUnit = 0.010000"));

    let _ = fs::remove_dir_all(&out_dir);
}

#[test]
fn organic_biped_exports_cleanly_to_usd_ue5_godot4_and_unity() {
    let out_dir = temp_dir("organic_engines");
    let script = r#"
units("m")
hero = biped_rig("hero", res=32, stiffness=0.55, cor=true, mode="cor")
walk = animate(hero, fps=30, loop=true, name="walk")
  | walk_cycle(stride=0.90, speed=1.25, step_height=0.11, lean=0.09, bounce=0.03)

export(hero, walk, out=[
  "hero.usda",
  "hero.ue.glb",
  "hero.ue.usda",
  "hero.godot.glb",
  "hero.unity.glb"
])
"#;

    let mut engine = BoneDryEngine::new();
    let res = engine
        .eval_script(script, false, &[], Some(&out_dir))
        .expect("organic multi-engine export failed");
    assert!(res.exported.len() >= 8); // 5 primary + ue_retarget_map + godot bonemap + unity avatar

    // 1. OpenUSD UsdSkel `.usda`
    let usda = fs::read_to_string(out_dir.join("hero.usda")).unwrap();
    assert!(usda.contains("def SkelRoot \"hero\""));
    assert!(usda.contains("def Skeleton \"Skeleton_0\""));
    assert!(usda.contains("def SkelAnimation \"Anim_0\""));
    assert!(usda.contains("SkelBindingAPI"));
    assert!(usda.contains("primvars:skel:jointIndices"));
    assert!(usda.contains("primvars:skel:jointWeights"));
    assert!(usda.contains("rotations.timeSamples"));

    // 2. UE5 `.ue.glb`, `.ue.usda`, & `.ue_retarget_map.json` (with auto-baked twist bones!)
    let ue_glb = fs::read(out_dir.join("hero.ue.glb")).unwrap();
    assert_eq!(&ue_glb[0..4], b"glTF");
    let ue_usda = fs::read_to_string(out_dir.join("hero.ue.usda")).unwrap();
    assert!(ue_usda.contains("metersPerUnit = 0.010000"));
    assert!(ue_usda.contains("forearm_L_twist_1"));
    let ue_map: Ue5RetargetMap = serde_json::from_str(
        &fs::read_to_string(out_dir.join("hero.ue_retarget_map.json")).unwrap(),
    )
    .unwrap();
    assert_eq!(ue_map.units, "cm");
    assert_eq!(ue_map.mannequin_bone_map.get("thigh_l").map(String::as_str), Some("thigh_L"));
    assert_eq!(ue_map.mannequin_bone_map.get("calf_l").map(String::as_str), Some("shin_L"));
    assert!(ue_map.baked_twist_bones.len() >= 4);

    // 3. Godot 4 `.godot.glb` & `.bonemap.tres` (`SkeletonProfileHumanoid`)
    let g_glb = fs::read(out_dir.join("hero.godot.glb")).unwrap();
    assert_eq!(&g_glb[0..4], b"glTF");
    let tres = fs::read_to_string(out_dir.join("hero.bonemap.tres")).unwrap();
    assert!(tres.contains("[gd_resource type=\"BoneMap\""));
    assert!(tres.contains("SkeletonProfileHumanoid"));
    assert!(tres.contains("bone_map/Hips = &\"pelvis\""));
    assert!(tres.contains("bone_map/LeftUpperLeg = &\"thigh_L\""));

    // 4. Unity `.unity.glb` & `.unity_avatar.json` (`HumanBodyBones` + root-motion speed)
    let u_glb = fs::read(out_dir.join("hero.unity.glb")).unwrap();
    assert_eq!(&u_glb[0..4], b"glTF");
    let u_avatar: UnityAvatarDescriptor = serde_json::from_str(
        &fs::read_to_string(out_dir.join("hero.unity_avatar.json")).unwrap(),
    )
    .unwrap();
    assert_eq!(u_avatar.avatar_type, "Humanoid");
    assert_eq!(u_avatar.human_body_bones.get("Hips").map(String::as_str), Some("pelvis"));
    assert_eq!(u_avatar.root_motion.declared_speed_mps, Some(1.25));
    assert!(u_avatar.root_motion.loop_time);
    assert!(u_avatar.baked_twist_bones.len() >= 4);

    // 5. Verify LH coordinate conversion helpers preserve watertightness & expected scaling
    let unit_box = TriMesh::make_box("b", 1.0, 2.0, 3.0);
    let ue_box = mesh_to_ue5_cm(&unit_box);
    assert!(ue_box.is_watertight());
    assert!((ue_box.aabb().extents() - Vec3::new(100.0, 200.0, 300.0)).length() < 1e-6);

    let unity_box = mesh_to_unity_lh_yup(&unit_box);
    assert!(unity_box.is_watertight());
    assert!((unity_box.aabb().extents() - Vec3::new(1.0, 3.0, 2.0)).length() < 1e-6);

    let _ = fs::remove_dir_all(&out_dir);
}
