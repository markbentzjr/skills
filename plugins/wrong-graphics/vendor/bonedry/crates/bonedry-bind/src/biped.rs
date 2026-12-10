use crate::gvb::{bind_geodesic_voxel, GvbConfig};
use bonedry_core::{RigGraph, Transform, TriMesh, Vec3};
use std::sync::Arc;

/// Build a semantic-tagged biped skeleton (`pelvis`, `spine`, `chest`, `head`, `thigh_L/R`,
/// `shin_L/R`, `foot_L/R`, `upper_arm_L/R`, `forearm_L/R`, `tail_1`, `tail_2`) bound via
/// Geodesic Voxel Binding + CoR skinning to `TriMesh::make_biped_proxy`.
pub fn build_standard_biped_rig(name: impl Into<String>, gvb_cfg: &GvbConfig) -> Result<RigGraph, String> {
    let mut rig = RigGraph::new(name);

    let pelvis = rig.add_bone_world("pelvis", None, Vec3::new(0.0, 0.0, 0.88), Vec3::new(0.0, 0.0, 1.06), Some("pelvis".into()));
    let spine = rig.add_bone_world("spine", Some(pelvis), Vec3::new(0.0, 0.0, 1.06), Vec3::new(0.0, 0.0, 1.28), Some("spine".into()));
    let chest = rig.add_bone_world("chest", Some(spine), Vec3::new(0.0, 0.0, 1.28), Vec3::new(0.0, 0.0, 1.48), Some("chest".into()));
    let _head = rig.add_bone_world("head", Some(chest), Vec3::new(0.0, 0.0, 1.48), Vec3::new(0.0, 0.0, 1.68), Some("head".into()));

    // Left leg (+Y)
    let thigh_l = rig.add_bone_world("thigh_L", Some(pelvis), Vec3::new(0.0, 0.11, 0.88), Vec3::new(0.0, 0.11, 0.46), Some("leg_L".into()));
    let shin_l = rig.add_bone_world("shin_L", Some(thigh_l), Vec3::new(0.0, 0.11, 0.46), Vec3::new(0.0, 0.11, 0.05), Some("leg_L".into()));
    let _foot_l = rig.add_bone_world("foot_L", Some(shin_l), Vec3::new(0.0, 0.11, 0.05), Vec3::new(0.11, 0.11, 0.04), Some("foot_L".into()));

    // Right leg (-Y)
    let thigh_r = rig.add_bone_world("thigh_R", Some(pelvis), Vec3::new(0.0, -0.11, 0.88), Vec3::new(0.0, -0.11, 0.46), Some("leg_R".into()));
    let shin_r = rig.add_bone_world("shin_R", Some(thigh_r), Vec3::new(0.0, -0.11, 0.46), Vec3::new(0.0, -0.11, 0.05), Some("leg_R".into()));
    let _foot_r = rig.add_bone_world("foot_R", Some(shin_r), Vec3::new(0.0, -0.11, 0.05), Vec3::new(0.11, -0.11, 0.04), Some("foot_R".into()));

    // Arms in clean A-pose (~35 deg outward) matching TriMesh::make_biped_proxy
    let uarm_l = rig.add_bone_world("upper_arm_L", Some(chest), Vec3::new(0.0, 0.21, 1.38), Vec3::new(0.0, 0.36, 1.13), Some("arm_L".into()));
    let _farm_l = rig.add_bone_world("forearm_L", Some(uarm_l), Vec3::new(0.0, 0.36, 1.13), Vec3::new(0.0, 0.48, 0.90), Some("arm_L".into()));

    let uarm_r = rig.add_bone_world("upper_arm_R", Some(chest), Vec3::new(0.0, -0.21, 1.38), Vec3::new(0.0, -0.36, 1.13), Some("arm_R".into()));
    let _farm_r = rig.add_bone_world("forearm_R", Some(uarm_r), Vec3::new(0.0, -0.36, 1.13), Vec3::new(0.0, -0.48, 0.90), Some("arm_R".into()));

    // Secondary tail chain (Rain World one-way layer)
    let tail_1 = rig.add_bone_world("tail_1", Some(pelvis), Vec3::new(-0.10, 0.0, 0.90), Vec3::new(-0.32, 0.0, 0.84), Some("tail".into()));
    let _tail_2 = rig.add_bone_world("tail_2", Some(tail_1), Vec3::new(-0.32, 0.0, 0.84), Vec3::new(-0.54, 0.0, 0.78), Some("tail".into()));

    let all_bones: Vec<_> = rig.links.iter().map(|l| l.id).collect();
    let mesh = Arc::new(TriMesh::make_biped_proxy("biped_body"));
    let (skinned, _) = bind_geodesic_voxel(&rig, mesh, Transform::IDENTITY, &all_bones, gvb_cfg)?;
    rig.skinned_meshes.push(skinned);
    Ok(rig)
}
