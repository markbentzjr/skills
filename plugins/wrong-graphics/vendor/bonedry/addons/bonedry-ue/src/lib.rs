use bonedry_bind::{bake_twist_bones, TwistBakeSpec};
use bonedry_core::{
    AddonManifest, BoneDryAddon, Clip, ExportArtifact, ExportContext, ExporterAddon, LintIssue,
    LintReport, LintRuleAddon, LintSeverity, RigGraph, RigProfileAddon, StateMachineSpec, TriMesh,
    Vec3,
};
use bonedry_export::export_glb_bytes;
use bonedry_usd::{emit_usda, UsdExportOptions};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// Convert BoneDry canonical RH Z-up meters -> Unreal Engine 5 LH Z-up centimeters (`100 * (x, -y, z)`).
#[inline]
pub fn z_up_m_to_ue5_cm(v: Vec3) -> Vec3 {
    Vec3::new(v.x * 100.0, -v.y * 100.0, v.z * 100.0)
}

/// Convert a `TriMesh` into UE5 LH Z-up centimeters with triangle winding flipped so outward normals stay intact.
pub fn mesh_to_ue5_cm(mesh: &TriMesh) -> TriMesh {
    let positions = mesh.positions.iter().map(|&p| z_up_m_to_ue5_cm(p)).collect();
    let indices = mesh.indices.iter().map(|&[a, b, c]| [a, c, b]).collect();
    let mut out = TriMesh::new(mesh.name.clone(), positions, indices);
    out.material = mesh.material.clone();
    out
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Ue5RetargetMap {
    pub engine: String,
    pub target_skeleton: String,
    pub source_rig: String,
    pub units: String,
    pub up_axis: String,
    pub handedness: String,
    pub baked_twist_bones: Vec<String>,
    pub root_motion_speed_mps: Option<f64>,
    /// Mapping from UE5 Quinn/Manny Mannequin bone name -> BoneDry source bone name.
    pub mannequin_bone_map: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sockets: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub state_machine: Option<StateMachineSpec>,
    pub interchange_notes: Vec<String>,
}

/// Map BoneDry semantic bone names/tags to Unreal Engine 5 Quinn/Manny Mannequin bones.
pub fn build_ue5_retarget_map(
    rig: &RigGraph,
    clip: Option<&Clip>,
    baked_twists: Vec<String>,
) -> Ue5RetargetMap {
    let mut map = BTreeMap::new();
    let candidates: &[(&str, &[&str])] = &[
        ("pelvis", &["pelvis", "hips"]),
        ("spine_01", &["spine", "spine_01"]),
        ("spine_03", &["chest", "spine_03"]),
        ("head", &["head"]),
        ("thigh_l", &["thigh_L", "thigh_l"]),
        ("calf_l", &["shin_L", "calf_l"]),
        ("foot_l", &["foot_L", "foot_l"]),
        ("thigh_r", &["thigh_R", "thigh_r"]),
        ("calf_r", &["shin_R", "calf_r"]),
        ("foot_r", &["foot_R", "foot_r"]),
        ("upperarm_l", &["upper_arm_L", "upperarm_l"]),
        ("lowerarm_l", &["forearm_L", "lowerarm_l"]),
        ("upperarm_r", &["upper_arm_R", "upperarm_r"]),
        ("lowerarm_r", &["forearm_R", "lowerarm_r"]),
    ];

    for &(ue_bone, names) in candidates {
        for &cand in names {
            if let Some(l) = rig.link_by_name(cand) {
                map.insert(ue_bone.to_string(), l.name.clone());
                break;
            }
        }
    }

    Ue5RetargetMap {
        engine: "Unreal Engine 5".into(),
        target_skeleton: "SK_Mannequin (Quinn/Manny)".into(),
        source_rig: rig.name.clone(),
        units: "cm".into(),
        up_axis: "Z".into(),
        handedness: "left".into(),
        baked_twist_bones: baked_twists,
        root_motion_speed_mps: clip.and_then(|c| c.declared_speed_mps),
        mannequin_bone_map: map,
        sockets: rig.sockets.iter().map(|s| format!("SOCKET_{}", s.name)).collect(),
        state_machine: clip.and_then(|c| c.state_machine.clone()),
        interchange_notes: vec![
            "Import .ue.glb or .ue.usda via UE5 Interchange; 4-influence skinning and twist bones pre-baked for GPU LBS.".into(),
            "UE 5.5/5.6 note: morph targets require glTF Interchange plugin; UE 5.7+ supports native morph & UsdSkel.".into(),
        ],
    }
}

/// Prepare a UE5-ready clone of `(rig, clip)` with automatic Swing-Twist bone baking on forearms/upper-arms
/// so UE5's LBS vertex shaders avoid candy-wrapper twist collapse.
fn prepare_ue5_rig_and_clip(
    rig: &RigGraph,
    clip: Option<&Clip>,
) -> Result<(RigGraph, Option<Clip>, Vec<String>), String> {
    let mut ue_rig = rig.clone();
    let mut ue_clip = clip.cloned();
    let mut baked_names = Vec::new();

    if !ue_rig.skinned_meshes.is_empty() {
        let twist_targets = ["forearm_L", "forearm_R", "upper_arm_L", "upper_arm_R"];
        for tname in twist_targets {
            if let Some(lid) = ue_rig.link_id(tname) {
                let ids = bake_twist_bones(
                    &mut ue_rig,
                    ue_clip.as_mut(),
                    &TwistBakeSpec { limb_link: lid, count: 2 },
                )?;
                for id in ids {
                    baked_names.push(ue_rig.links[id.0].name.clone());
                }
            }
        }
    }
    Ok((ue_rig, ue_clip, baked_names))
}

fn companion_retarget_path(base: &Path) -> PathBuf {
    let mut p = base.to_path_buf();
    let fname = base
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("rig");
    let stem = fname
        .strip_suffix(".ue.glb")
        .or_else(|| fname.strip_suffix(".ue.usda"))
        .unwrap_or(fname);
    p.set_file_name(format!("{stem}.ue_retarget_map.json"));
    p
}

pub struct Ue5RigProfile;

impl RigProfileAddon for Ue5RigProfile {
    fn id(&self) -> &str {
        "ue5.rig"
    }

    fn description(&self) -> &str {
        "Unreal Engine 5 rig profile (cm LH Z-up, Quinn/Manny Mannequin retarget map, auto swing-twist baking, UsdSkel)"
    }

    fn validate(&self, rig: &RigGraph) -> LintReport {
        let mut rep = LintReport::default();
        if rig.links.is_empty() {
            rep.push(LintIssue {
                severity: LintSeverity::Error,
                code: "UE5_EMPTY_RIG".into(),
                message: "UE5 export requires at least one root link".into(),
                time_range: None,
                links: Vec::new(),
                contact_point: None,
            });
            return rep;
        }
        for l in &rig.links {
            if l.name.contains(' ') {
                rep.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "UE5_BONE_WHITESPACE".into(),
                    message: format!("link '{}' contains whitespace; Unreal Control Rig prefers snake_case", l.name),
                    time_range: None,
                    links: vec![l.name.clone()],
                    contact_point: None,
                });
            }
        }
        rep
    }
}

pub struct Ue5CompatibilityLint;

impl LintRuleAddon for Ue5CompatibilityLint {
    fn id(&self) -> &str {
        "ue5.compat"
    }

    fn check(&self, rig: &RigGraph, _clip: Option<&Clip>) -> LintReport {
        Ue5RigProfile.validate(rig)
    }
}

pub struct Ue5GlbExporter;

impl ExporterAddon for Ue5GlbExporter {
    fn id(&self) -> &str {
        "ue.glb"
    }

    fn extensions(&self) -> &[&str] {
        &[".ue.glb"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let (ue_rig, ue_clip, baked) = prepare_ue5_rig_and_clip(ctx.rig, ctx.clip)?;
        let bytes = export_glb_bytes(&ue_rig, ue_clip.as_ref())?;
        let retarget = build_ue5_retarget_map(&ue_rig, ue_clip.as_ref(), baked);
        let retarget_json = serde_json::to_vec_pretty(&retarget).map_err(|e| e.to_string())?;
        Ok(vec![
            ExportArtifact {
                path: ctx.requested_path.clone(),
                bytes,
                mime: "model/gltf-binary".into(),
            },
            ExportArtifact {
                path: companion_retarget_path(&ctx.requested_path),
                bytes: retarget_json,
                mime: "application/json".into(),
            },
        ])
    }
}

pub struct Ue5UsdaExporter;

impl ExporterAddon for Ue5UsdaExporter {
    fn id(&self) -> &str {
        "ue.usda"
    }

    fn extensions(&self) -> &[&str] {
        &[".ue.usda"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let (ue_rig, ue_clip, baked) = prepare_ue5_rig_and_clip(ctx.rig, ctx.clip)?;
        // Unreal Engine 5 OpenUSD convention: Z-up, centimeters (`metersPerUnit = 0.01`, scale = 100.0)
        let opts = UsdExportOptions {
            meters_per_unit: 0.01,
            length_scale: 100.0,
            include_physics: true,
            include_skel: true,
            ..UsdExportOptions::default()
        };
        let usda = emit_usda(&ue_rig, ue_clip.as_ref(), &opts);
        let retarget = build_ue5_retarget_map(&ue_rig, ue_clip.as_ref(), baked);
        let retarget_json = serde_json::to_vec_pretty(&retarget).map_err(|e| e.to_string())?;
        Ok(vec![
            ExportArtifact {
                path: ctx.requested_path.clone(),
                bytes: usda.into_bytes(),
                mime: "text/plain".into(),
            },
            ExportArtifact {
                path: companion_retarget_path(&ctx.requested_path),
                bytes: retarget_json,
                mime: "application/json".into(),
            },
        ])
    }
}

/// First-party Forma-style Unreal Engine 5 addon: `.ue.glb`, `.ue.usda` (cm UsdSkel/UsdPhysics),
/// automatic Swing-Twist bone baking, and UE5 Quinn/Manny Mannequin retarget map generation.
pub struct UnrealAddon;

impl BoneDryAddon for UnrealAddon {
    fn manifest(&self) -> AddonManifest {
        AddonManifest {
            id: "bonedry-ue".into(),
            version: env!("CARGO_PKG_VERSION").into(),
            description: "Unreal Engine 5 (.ue.glb, .ue.usda cm UsdSkel) with auto swing-twist baking & Mannequin retarget map".into(),
            extensions: vec![".ue.glb".into(), ".ue.usda".into()],
            profiles: vec!["ue5.rig".into()],
        }
    }

    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        vec![Box::new(Ue5GlbExporter), Box::new(Ue5UsdaExporter)]
    }

    fn rig_profiles(&self) -> Vec<Box<dyn RigProfileAddon>> {
        vec![Box::new(Ue5RigProfile)]
    }

    fn lint_rules(&self) -> Vec<Box<dyn LintRuleAddon>> {
        vec![Box::new(Ue5CompatibilityLint)]
    }
}
