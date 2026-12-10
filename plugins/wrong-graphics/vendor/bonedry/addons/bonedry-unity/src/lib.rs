use bonedry_bind::{bake_twist_bones, TwistBakeSpec};
use bonedry_core::{
    AddonManifest, BoneDryAddon, Clip, Clip2D, ExportArtifact, ExportContext, ExportContext2D,
    ExporterAddon, JointKind2D, LintIssue, LintReport, LintSeverity, Rig2D, RigGraph,
    RigProfileAddon, StateMachineSpec, TriMesh, Vec3,
};
use bonedry_export::export_glb_bytes;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// Convert BoneDry canonical RH Z-up meters -> Unity LH Y-up meters (`(x, y, z) -> (x, z, y)`).
/// Determinant = -1 (switches handedness to left-handed while mapping +Z up -> +Y up and +Y -> +Z).
#[inline]
pub fn z_up_rh_to_unity_lh_yup(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, v.y)
}

/// Convert a `TriMesh` into Unity LH Y-up meters with triangle winding flipped so outward normals stay intact.
pub fn mesh_to_unity_lh_yup(mesh: &TriMesh) -> TriMesh {
    let positions = mesh.positions.iter().map(|&p| z_up_rh_to_unity_lh_yup(p)).collect();
    let indices = mesh.indices.iter().map(|&[a, b, c]| [a, c, b]).collect();
    let mut out = TriMesh::new(mesh.name.clone(), positions, indices);
    out.material = mesh.material.clone();
    out
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UnityAvatarDescriptor {
    pub engine: String,
    pub source_rig: String,
    pub units: String,
    pub up_axis: String,
    pub handedness: String,
    pub avatar_type: String,
    pub baked_twist_bones: Vec<String>,
    pub human_body_bones: BTreeMap<String, String>,
    pub root_motion: UnityRootMotionMeta,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub animator_state_machine: Option<StateMachineSpec>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UnityRootMotionMeta {
    pub loop_time: bool,
    pub declared_speed_mps: Option<f64>,
    pub clip_duration_s: f64,
    pub bake_root_transform_y: bool,
}

pub fn build_unity_avatar_descriptor(
    rig: &RigGraph,
    clip: Option<&Clip>,
    baked_twists: Vec<String>,
) -> UnityAvatarDescriptor {
    let mut map = BTreeMap::new();
    let pairs: &[(&str, &[&str])] = &[
        ("Hips", &["pelvis", "hips"]),
        ("Spine", &["spine", "spine_01"]),
        ("Chest", &["chest", "spine_03"]),
        ("Head", &["head"]),
        ("LeftUpperLeg", &["thigh_L", "thigh_l"]),
        ("LeftLowerLeg", &["shin_L", "calf_l"]),
        ("LeftFoot", &["foot_L", "foot_l"]),
        ("RightUpperLeg", &["thigh_R", "thigh_r"]),
        ("RightLowerLeg", &["shin_R", "calf_r"]),
        ("RightFoot", &["foot_R", "foot_r"]),
        ("LeftUpperArm", &["upper_arm_L", "upperarm_l"]),
        ("LeftLowerArm", &["forearm_L", "lowerarm_l"]),
        ("RightUpperArm", &["upper_arm_R", "upperarm_r"]),
        ("RightLowerArm", &["forearm_R", "lowerarm_r"]),
    ];
    for &(unity_bone, cands) in pairs {
        for &c in cands {
            if let Some(l) = rig.link_by_name(c) {
                map.insert(unity_bone.to_string(), l.name.clone());
                break;
            }
        }
    }

    let avatar_type = if map.len() >= 10 { "Humanoid" } else { "Generic" }.into();
    UnityAvatarDescriptor {
        engine: "Unity".into(),
        source_rig: rig.name.clone(),
        units: "m".into(),
        up_axis: "Y".into(),
        handedness: "left".into(),
        avatar_type,
        baked_twist_bones: baked_twists,
        human_body_bones: map,
        root_motion: UnityRootMotionMeta {
            loop_time: clip.map(|c| c.looped).unwrap_or(false),
            declared_speed_mps: clip.and_then(|c| c.declared_speed_mps),
            clip_duration_s: clip.map(|c| c.duration).unwrap_or(0.0),
            bake_root_transform_y: true,
        },
        animator_state_machine: clip.and_then(|c| c.state_machine.clone()),
    }
}

fn companion_avatar_path(base: &Path) -> PathBuf {
    let mut p = base.to_path_buf();
    let fname = base.file_name().and_then(|s| s.to_str()).unwrap_or("rig");
    let stem = fname.strip_suffix(".unity.glb").unwrap_or(fname);
    p.set_file_name(format!("{stem}.unity_avatar.json"));
    p
}

pub struct UnityRigProfile;

impl RigProfileAddon for UnityRigProfile {
    fn id(&self) -> &str {
        "unity.avatar"
    }

    fn description(&self) -> &str {
        "Unity Humanoid/Generic Avatar profile (LH Y-up meters, auto twist bones, root-motion metadata)"
    }

    fn validate(&self, rig: &RigGraph) -> LintReport {
        let mut rep = LintReport::default();
        if rig.links.is_empty() {
            rep.push(LintIssue {
                severity: LintSeverity::Error,
                code: "UNITY_EMPTY_RIG".into(),
                message: "Unity export requires at least one root transform".into(),
                time_range: None,
                links: Vec::new(),
                contact_point: None,
            });
        }
        rep
    }
}

pub struct UnityGlbExporter;

impl ExporterAddon for UnityGlbExporter {
    fn id(&self) -> &str {
        "unity.glb"
    }

    fn extensions(&self) -> &[&str] {
        &[".unity.glb"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let mut u_rig = ctx.rig.clone();
        let mut u_clip = ctx.clip.cloned();
        let mut baked = Vec::new();

        if !u_rig.skinned_meshes.is_empty() {
            for tname in ["forearm_L", "forearm_R", "upper_arm_L", "upper_arm_R"] {
                if let Some(lid) = u_rig.link_id(tname) {
                    if let Ok(ids) = bake_twist_bones(
                        &mut u_rig,
                        u_clip.as_mut(),
                        &TwistBakeSpec { limb_link: lid, count: 2 },
                    ) {
                        for id in ids {
                            baked.push(u_rig.links[id.0].name.clone());
                        }
                    }
                }
            }
        }

        // Standard glTFFast / Unity glTF importer ingests RH Y-up .glb and applies LH conversion cleanly.
        let glb_bytes = export_glb_bytes(&u_rig, u_clip.as_ref())?;
        let desc = build_unity_avatar_descriptor(&u_rig, u_clip.as_ref(), baked);
        let desc_json = serde_json::to_vec_pretty(&desc).map_err(|e| e.to_string())?;

        Ok(vec![
            ExportArtifact {
                path: ctx.requested_path.clone(),
                bytes: glb_bytes,
                mime: "model/gltf-binary".into(),
            },
            ExportArtifact {
                path: companion_avatar_path(&ctx.requested_path),
                bytes: desc_json,
                mime: "application/json".into(),
            },
        ])
    }
}

/// Unity 2D Animation Package / SpriteSkin + HingeJoint2D descriptor exporter (`.unity2d.json`).
pub struct Unity2DExporter;

impl ExporterAddon for Unity2DExporter {
    fn id(&self) -> &str { "unity.2d.json" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("Unity 2D (.unity2d.json) targets 2D rigs".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".unity2d.json"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let bytes = emit_unity_2d_json(ctx.rig, ctx.clip)?;
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "application/json".into(),
        }])
    }
}

pub fn emit_unity_2d_json(rig: &Rig2D, clip: Option<&Clip2D>) -> Result<Vec<u8>, String> {
    let bones: Vec<_> = rig
        .links
        .iter()
        .map(|l| {
            serde_json::json!({
                "id": l.id.0,
                "name": l.name,
                "position": [l.rest_world.pos.x, l.rest_world.pos.y],
                "rotationDeg": l.rest_world.rot.angle().to_degrees(),
                "length": l.bone_length.unwrap_or(0.1),
                "sortingOrder": l.z_order,
                "mass": l.inertial.mass,
                "inertia": l.inertial.inertia_z,
                "isStatic": l.is_static,
            })
        })
        .collect();

    let hinge_joints_2d: Vec<_> = rig
        .joints
        .iter()
        .map(|j| {
            let (jtype, limits_deg) = match j.kind {
                JointKind2D::Revolute { range } => (
                    "HingeJoint2D",
                    range.map(|(lo, hi)| [lo.to_degrees(), hi.to_degrees()]),
                ),
                JointKind2D::Prismatic { range, .. } => ("SliderJoint2D", range.map(|(a, b)| [a, b])),
                JointKind2D::Distance { min, max, .. } => ("DistanceJoint2D", Some([min, max])),
                JointKind2D::Spring { rest_len, .. } => ("SpringJoint2D", Some([rest_len, rest_len])),
                JointKind2D::Wheel { .. } => ("WheelJoint2D", None),
                JointKind2D::Fixed | JointKind2D::Weld { .. } => ("FixedJoint2D", None),
            };
            serde_json::json!({
                "name": j.name,
                "component": jtype,
                "connectedBody": rig.links[j.parent.0].name,
                "body": rig.links[j.child.0].name,
                "anchor": [j.anchor_child.x, j.anchor_child.y],
                "connectedAnchor": [j.anchor_parent.x, j.anchor_parent.y],
                "limits": limits_deg,
            })
        })
        .collect();

    let sprite_skins: Vec<_> = rig
        .skinned_meshes
        .iter()
        .map(|sm| {
            serde_json::json!({
                "name": sm.name,
                "sortingOrder": sm.z_order,
                "boneNames": sm.joint_links.iter().map(|id| rig.links[id.0].name.as_str()).collect::<Vec<_>>(),
                "vertices": sm.mesh.positions.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>(),
                "indices": sm.mesh.indices,
                "boneIndices": sm.joints,
                "boneWeights": sm.weights,
            })
        })
        .collect();

    let sockets: Vec<_> = rig
        .sockets
        .iter()
        .map(|s| {
            serde_json::json!({
                "name": s.name,
                "parent": rig.links.get(s.parent.0).map(|l| l.name.as_str()).unwrap_or(""),
                "localOffset": [s.local_offset.x, s.local_offset.y],
                "localAngleDeg": s.local_angle.to_degrees(),
            })
        })
        .collect();
    let clips: Vec<_> = clip.map(|c| c.all_clips()).unwrap_or_default();

    let doc = serde_json::json!({
        "engine": "Unity2D",
        "package": "com.unity.2d.animation",
        "coords": "rh-yup-meters-ccw-deg",
        "pixelsPerUnit": rig.ppu,
        "rig": rig.name,
        "bones": bones,
        "sockets": sockets,
        "joints2D": hinge_joints_2d,
        "spriteSkins": sprite_skins,
        "ikSolvers2D": rig.ik_constraints,
        "clip": clip,
        "clips": clips,
        "stateMachine": clip.and_then(|c| c.state_machine.as_ref()),
    });
    serde_json::to_vec_pretty(&doc).map_err(|e| format!("failed to serialize .unity2d.json: {e}"))
}

/// First-party Forma-style Unity addon: 3D `.unity.glb` + `.unity_avatar.json` and 2D `.unity2d.json`.
pub struct UnityAddon;

impl BoneDryAddon for UnityAddon {
    fn manifest(&self) -> AddonManifest {
        AddonManifest {
            id: "bonedry-unity".into(),
            version: env!("CARGO_PKG_VERSION").into(),
            description: "Unity 3D (.unity.glb + .unity_avatar.json) and 2D SpriteSkin/HingeJoint2D (.unity2d.json)".into(),
            extensions: vec![".unity.glb".into(), ".unity2d.json".into()],
            profiles: vec!["unity.avatar".into(), "unity.2d".into()],
        }
    }

    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        vec![Box::new(UnityGlbExporter), Box::new(Unity2DExporter)]
    }

    fn rig_profiles(&self) -> Vec<Box<dyn RigProfileAddon>> {
        vec![Box::new(UnityRigProfile)]
    }
}
