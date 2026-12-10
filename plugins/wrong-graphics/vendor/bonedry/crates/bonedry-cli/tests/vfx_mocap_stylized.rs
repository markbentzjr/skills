//! End-to-end tests covering:
//! 1. `.bvh` mocap parsing, auto cm->m Z-up conversion, canonical bone normalization & `clean_mocap()`,
//! 2. Stylized & combat-feel toolkit (`stepped`, `squash_stretch`, `hitstop`, `jiggle_bone`) in 3D & 2D,
//! 3. VFX OpenUSD (`velocities`, `accelerations`, sub-frame `shutter`, `UsdGeomBasisCurves` groom, `.layered.usda`).

use bonedry_cli::BoneDryEngine;
use std::fs;
use std::path::PathBuf;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("crates/")
        .parent()
        .expect("repo root")
        .to_path_buf()
}

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("bonedry_vfx_{tag}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

#[test]
fn bvh_import_and_clean_mocap_passes_strict_zero_warnings() {
    let mut eng = BoneDryEngine::new();
    let out_dir = temp_dir("bvh");
    let ex = repo_root().join("examples/mocap_bvh_cleanup.bd");
    let src = fs::read_to_string(&ex).expect("read mocap_bvh_cleanup.bd");
    let outs = [
        out_dir.join("mocap.png"),
        out_dir.join("mocap.glb"),
        out_dir.join("mocap.usda"),
    ];
    let res = eng
        .eval_script(&src, true, &outs, ex.parent())
        .expect("BVH cleanup pipeline should succeed");
    if let Some(lint) = res.lint {
        assert!(lint.issues.is_empty(), "expected 0 issues, got {:?}", lint.issues);
    }
    assert!(fs::read(&outs[0]).expect("png").starts_with(b"\x89PNG"));
    assert!(fs::read(&outs[1]).expect("glb").starts_with(b"glTF"));
    let usda = fs::read_to_string(&outs[2]).expect("usda");
    assert!(usda.starts_with("#usda 1.0"));
}

#[test]
fn stylized_combat_3d_and_2d_pass_strict_zero_warnings() {
    let mut eng = BoneDryEngine::new();
    let out_dir = temp_dir("stylized");
    let ex = repo_root().join("examples/stylized_combat_3d.bd");
    let src = fs::read_to_string(&ex).expect("read stylized_combat_3d.bd");
    let outs = [out_dir.join("stylized.png"), out_dir.join("stylized.glb")];
    let res = eng
        .eval_script(&src, true, &outs, ex.parent())
        .expect("stylized 3D combat pipeline should succeed");
    if let Some(lint) = res.lint {
        assert!(lint.issues.is_empty(), "3D issues: {:?}", lint.issues);
    }
    assert!(fs::read(&outs[0]).expect("png").starts_with(b"\x89PNG"));

    let src_2d = r#"
hero = biped_2d("hero2d", height=1.75)
  | socket("weapon_R", parent="forearm_R", at=(0.24, 0.0), angle=0)
  | equip("greatsword", socket="weapon_R")
clip = hero
  | animate(name="slash2d", duration=0.75, fps=30, loop=false)
  | swing_attack(arm="right", damage=35)
  | jiggle_bone("torso", stiffness=70, damping=5.0, amp=0.35)
  | hitstop(at=0.25, frames=3, shake=0.015)
  | stepped(fps=12, keep_root_smooth=true)
  | lint(swept_collision=false)
"#;
    let out_2d = [out_dir.join("stylized2d.png")];
    let res2 = eng
        .eval_script(src_2d, true, &out_2d, None)
        .expect("stylized 2D pipeline should succeed");
    if let Some(lint2) = res2.lint {
        assert!(lint2.issues.is_empty(), "2D issues: {:?}", lint2.issues);
    }
    assert!(fs::read(&out_2d[0]).expect("2d png").starts_with(b"\x89PNG"));
}

#[test]
fn vfx_groom_curves_shutter_velocities_and_layered_usd_export() {
    let mut eng = BoneDryEngine::new();
    let out_dir = temp_dir("vfx_usd");
    let ex = repo_root().join("examples/vfx_groom_cfx_usd.bd");
    let src = fs::read_to_string(&ex).expect("read vfx_groom_cfx_usd.bd");
    let outs = [
        out_dir.join("vfx_shot.png"),
        out_dir.join("vfx_shot.usda"),
        out_dir.join("vfx_shot.layered.usda"),
    ];
    let res = eng
        .eval_script(&src, true, &outs, ex.parent())
        .expect("VFX groom + USD pipeline should succeed");
    if let Some(lint) = res.lint {
        assert!(lint.issues.is_empty(), "expected 0 issues, got {:?}", lint.issues);
    }

    assert!(fs::read(&outs[0]).expect("png").starts_with(b"\x89PNG"));

    let usda = fs::read_to_string(&outs[1]).expect("valid utf8 usda");
    assert!(usda.contains("def BasisCurves \"groom_hero_groom\""), "missing UsdGeomBasisCurves");
    assert!(usda.contains("uniform token basis = \"catmullRom\""), "missing Catmull-Rom basis");
    assert!(usda.contains("vector3f[] velocities.timeSamples"), "missing motion-blur velocities");
    assert!(usda.contains("vector3f[] accelerations.timeSamples"), "missing motion-blur accelerations");
    assert!(
        usda.contains("0.250:") || usda.contains("0.750:"),
        "missing sub-frame shutter samples"
    );

    let layered_root = fs::read_to_string(&outs[2]).expect("layered root utf8");
    assert!(layered_root.contains("subLayers = ["), "missing subLayers");
    assert!(layered_root.contains("@./vfx_shot_cfx.usda@"), "missing cfx sublayer");
    assert!(layered_root.contains("@./vfx_shot_anim.usda@"), "missing anim sublayer");
    assert!(layered_root.contains("@./vfx_shot_rig.usda@"), "missing rig sublayer");

    let rig_layer = fs::read_to_string(out_dir.join("vfx_shot_rig.usda")).expect("rig layer");
    let anim_layer = fs::read_to_string(out_dir.join("vfx_shot_anim.usda")).expect("anim layer");
    let cfx_layer = fs::read_to_string(out_dir.join("vfx_shot_cfx.usda")).expect("cfx layer");
    assert!(rig_layer.contains("def Skeleton"));
    assert!(anim_layer.contains("def SkelAnimation"));
    assert!(cfx_layer.contains("def BasisCurves \"groom_hero_groom\""));
    assert!(cfx_layer.contains("def Mesh \"cloth_cape\""));
}
