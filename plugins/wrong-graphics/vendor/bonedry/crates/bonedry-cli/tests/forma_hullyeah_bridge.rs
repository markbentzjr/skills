use bonedry_bind::{bind_rigid_assembly, PartInput};
use bonedry_cli::BoneDryEngine;
use bonedry_core::{RigGraph, Transform, TriMesh, Vec3};
use bonedry_export::{export_glb_bytes, import_glb_bytes};
use std::path::PathBuf;
use std::sync::Arc;

/// Construct a Hullyeah-format conditioned multi-part `.glb` containing visual parts,
/// `UCX_<part>_<idx>` convex collision hulls, and `<part>_LOD1` LOD meshes.
fn build_hullyeah_conditioned_glb() -> Vec<u8> {
    let base_vis = TriMesh::make_box("base", 0.40, 0.30, 0.08).with_color(0.3, 0.35, 0.4);
    let base_ucx = TriMesh::make_box("UCX_base_00", 0.40, 0.30, 0.08);
    let base_lod1 = TriMesh::make_box("base_LOD1", 0.39, 0.29, 0.08);

    let arm_vis = TriMesh::make_box("arm", 0.36, 0.06, 0.06).with_color(0.85, 0.45, 0.15);
    let arm_ucx_0 = TriMesh::make_box("UCX_arm_00", 0.18, 0.06, 0.06);
    let arm_ucx_1 = TriMesh::make_box("UCX_arm_01", 0.18, 0.06, 0.06);
    let arm_lod1 = TriMesh::make_box("arm_LOD1", 0.36, 0.06, 0.06);

    let post_vis = TriMesh::make_box("post", 0.08, 0.08, 0.26).with_color(0.75, 0.2, 0.2);
    let post_ucx = TriMesh::make_box("UCX_post_00", 0.08, 0.08, 0.26);

    // Pack all 9 nodes as sibling glTF nodes (just like Hullyeah's `decompose(per_part=true)` + `lod`)
    let parts = vec![
        PartInput {
            name: "base".into(),
            mesh: Arc::new(base_vis),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.04)),
            tags: vec![],
        },
        PartInput {
            name: "UCX_base_00".into(),
            mesh: Arc::new(base_ucx),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.04)),
            tags: vec![],
        },
        PartInput {
            name: "base_LOD1".into(),
            mesh: Arc::new(base_lod1),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.04)),
            tags: vec![],
        },
        PartInput {
            name: "arm".into(),
            mesh: Arc::new(arm_vis),
            rest_world: Transform::from_pos(Vec3::new(0.18, 0.0, 0.14)),
            tags: vec![],
        },
        PartInput {
            name: "UCX_arm_00".into(),
            mesh: Arc::new(arm_ucx_0),
            rest_world: Transform::from_pos(Vec3::new(0.09, 0.0, 0.14)),
            tags: vec![],
        },
        PartInput {
            name: "UCX_arm_01".into(),
            mesh: Arc::new(arm_ucx_1),
            rest_world: Transform::from_pos(Vec3::new(0.27, 0.0, 0.14)),
            tags: vec![],
        },
        PartInput {
            name: "arm_LOD1".into(),
            mesh: Arc::new(arm_lod1),
            rest_world: Transform::from_pos(Vec3::new(0.18, 0.0, 0.14)),
            tags: vec![],
        },
        PartInput {
            name: "post".into(),
            mesh: Arc::new(post_vis),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.22, 0.15)),
            tags: vec![],
        },
        PartInput {
            name: "UCX_post_00".into(),
            mesh: Arc::new(post_ucx),
            rest_world: Transform::from_pos(Vec3::new(0.0, 0.22, 0.15)),
            tags: vec![],
        },
    ];

    let rig: RigGraph = bind_rigid_assembly("hullyeah_assembly", &parts, Some("base"), 2700.0).unwrap();
    export_glb_bytes(&rig, None).unwrap()
}

#[test]
fn hullyeah_ucx_and_lod_import_ccd_and_multiformat_export() {
    let glb_bytes = build_hullyeah_conditioned_glb();

    // 1. Direct importer classifies 3 visual parts and attaches UCX hulls + LODs in local space
    let imported = import_glb_bytes(&glb_bytes).unwrap();
    assert_eq!(imported.len(), 3, "expected 3 visual parts, got {:?}", imported.iter().map(|p| &p.name).collect::<Vec<_>>());
    let arm = imported.iter().find(|p| p.name == "arm").unwrap();
    assert_eq!(arm.collision_hulls.len(), 2, "arm should have 2 UCX hulls");
    assert_eq!(arm.lod_meshes.len(), 1, "arm should have 1 LOD mesh");
    assert_eq!(arm.lod_meshes[0].0, 1);
    // Verify UCX_arm_00 & UCX_arm_01 were transformed into arm's local frame (-0.09 and +0.09 along X)
    let c0 = arm.collision_hulls[0].aabb().center();
    let c1 = arm.collision_hulls[1].aabb().center();
    assert!((c0.x + 0.09).abs() < 1e-4, "UCX_arm_00 local center x expected -0.09, got {}", c0.x);
    assert!((c1.x - 0.09).abs() < 1e-4, "UCX_arm_01 local center x expected +0.09, got {}", c1.x);

    // 2. Mount as stdin ("-") just like `hullyeah --in - --out - | bonedry eval --in - -e ...`
    let mut engine = BoneDryEngine::new_in_memory();
    engine.mount_file("-", glb_bytes);

    // Sweep arm 0 -> 120 deg around Z so it collides with `post` at (0, 0.22, 0.15) via UCX hulls!
    let code_hit = r#"
        asm = load()
        rig = asm | rig_from_parts(root="base", name="hullyeah_rig")
            | joint("j_arm", parent="base", child="arm", type="hinge", anchor=(0, 0, 0.14), axis=(0, 0, 1))
            | joint("j_post", parent="base", child="post", type="fixed")
        clip = rig | animate(name="sweep", duration=1.0, fps=30, loop=false)
            | actuate("j_arm", from=0, to=120)
            | lint(swept_collision=true)
    "#;
    let out_hit = engine
        .eval_script(
            code_hit,
            false,
            &[
                PathBuf::from("out.glb"),
                PathBuf::from("out.mjcf"),
                PathBuf::from("out.urdf"),
                PathBuf::from("out.usda"),
            ],
            None,
        )
        .unwrap();

    assert_eq!(out_hit.links, 3);
    let lint = out_hit.lint.as_ref().expect("swept CCD must catch arm-post UCX collision");
    assert!(
        lint.issues.iter().any(|i| i.code == "SWEPT_INTERPENETRATION"),
        "expected SWEPT_INTERPENETRATION via UCX hulls, got {:?}",
        lint.issues
    );

    // 3. Verify all 4 exported formats preserve UCX_* collision hulls
    let arts = engine.take_captured_outputs();
    let glb_out = arts.iter().find(|a| a.path == PathBuf::from("out.glb")).unwrap();
    let mjcf_out = std::str::from_utf8(&arts.iter().find(|a| a.path == PathBuf::from("out.mjcf")).unwrap().bytes).unwrap();
    let urdf_out = std::str::from_utf8(&arts.iter().find(|a| a.path == PathBuf::from("out.urdf")).unwrap().bytes).unwrap();
    let usda_out = std::str::from_utf8(&arts.iter().find(|a| a.path == PathBuf::from("out.usda")).unwrap().bytes).unwrap();

    // Round-trip `.glb` preserves all 4 UCX hulls!
    let roundtrip = import_glb_bytes(&glb_out.bytes).unwrap();
    assert_eq!(roundtrip.len(), 3);
    let rt_arm = roundtrip.iter().find(|p| p.name == "arm").unwrap();
    assert_eq!(rt_arm.collision_hulls.len(), 2);

    // `.mjcf` separates visual (contype="0") from UCX convex hulls
    assert!(mjcf_out.contains("mesh name=\"ucx_arm_00\""));
    assert!(mjcf_out.contains("mesh name=\"ucx_arm_01\""));
    assert!(mjcf_out.contains("contype=\"0\" conaffinity=\"0\""));
    assert!(mjcf_out.contains("geom name=\"col_arm_00\""));

    // `.urdf` emits per-hull `<collision name="UCX_arm_00">`
    assert!(urdf_out.contains("<collision name=\"UCX_arm_00\">"));
    assert!(urdf_out.contains("<collision name=\"UCX_arm_01\">"));

    // `.usda` emits `PhysicsMeshCollisionAPI` + `convexHull` on `UCX_arm_00`
    assert!(usda_out.contains("def Mesh \"UCX_arm_00\""));
    assert!(usda_out.contains("PhysicsMeshCollisionAPI"));
    assert!(usda_out.contains("physics:approximation = \"convexHull\""));
}

#[test]
fn walk_cycle_and_wind_sway_zero_seam_warnings() {
    let mut engine = BoneDryEngine::new_in_memory();

    let tree_code = r#"
        rig = tree_rig("oak", res=28)
        clip = rig | animate(name="breeze", duration=2.0, fps=30, loop=true)
            | wind_sway(speed=5.5, gust_hz=0.5, dir=(1, 0.25, 0))
            | lint(swept_collision=false)
    "#;
    let tree_out = engine.eval_script(tree_code, true, &[], None).unwrap();
    assert!(
        tree_out.lint.is_none(),
        "expected 0-token clean wind_sway lint, got {:?}",
        tree_out.lint
    );

    let biped_code = r#"
        rig = biped_rig("hero", res=32, mode="cor")
        clip = rig | animate(name="walk", duration=1.0, fps=30, loop=true)
            | walk_cycle(speed=1.35, stride=0.68, step_height=0.11, bounce=0.04)
            | lint(swept_collision=false, foot_slide=true, skin_collapse=true)
    "#;
    let biped_out = engine.eval_script(biped_code, true, &[], None).unwrap();
    if let Some(ref rep) = biped_out.lint {
        let seam_issues: Vec<_> = rep
            .issues
            .iter()
            .filter(|i| i.code == "LOOP_SEAM_VEL" || i.code == "LOOP_SEAM_ROT")
            .collect();
        assert!(
            seam_issues.is_empty(),
            "expected zero loop-seam warnings on walk_cycle, got {:?}",
            seam_issues
        );
    }
}
