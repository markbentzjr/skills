use crate::gvb::{bind_geodesic_voxel, GvbConfig};
use bonedry_core::{Axis, MaterialPbr, Quat, RigGraph, Transform, TriMesh, Vec3};
use std::sync::Arc;

/// Build a biomechanical botanical tree rig aligned with the `../rootcause` contract
/// (`trunk` -> `branch` -> `twig` semantic tags + GVB/CoR skinning) for wind-sway & export verification.
pub fn build_rootcause_tree_rig(
    name: impl Into<String>,
    gvb_cfg: &GvbConfig,
) -> Result<RigGraph, String> {
    let mut rig = RigGraph::new(name);

    let root = rig.add_bone_world("trunk_base", None, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.80), Some("trunk".into()));
    let mid = rig.add_bone_world("trunk_mid", Some(root), Vec3::new(0.0, 0.0, 0.80), Vec3::new(0.0, 0.0, 1.60), Some("trunk".into()));
    let top = rig.add_bone_world("trunk_top", Some(mid), Vec3::new(0.0, 0.0, 1.60), Vec3::new(0.0, 0.0, 2.30), Some("branch".into()));

    let b1 = rig.add_bone_world("branch_1", Some(mid), Vec3::new(0.0, 0.0, 1.35), Vec3::new(0.55, 0.30, 1.85), Some("branch".into()));
    let _t1 = rig.add_bone_world("twig_1", Some(b1), Vec3::new(0.55, 0.30, 1.85), Vec3::new(0.95, 0.50, 2.15), Some("twig".into()));

    let b2 = rig.add_bone_world("branch_2", Some(mid), Vec3::new(0.0, 0.0, 1.45), Vec3::new(-0.50, 0.35, 1.95), Some("branch".into()));
    let _t2 = rig.add_bone_world("twig_2", Some(b2), Vec3::new(-0.50, 0.35, 1.95), Vec3::new(-0.85, 0.55, 2.25), Some("twig".into()));

    let b3 = rig.add_bone_world("branch_3", Some(top), Vec3::new(0.0, 0.0, 1.75), Vec3::new(0.10, -0.58, 2.20), Some("branch".into()));
    let _t3 = rig.add_bone_world("twig_3", Some(b3), Vec3::new(0.10, -0.58, 2.20), Vec3::new(0.20, -0.95, 2.50), Some("twig".into()));

    // Build proxy botanical mesh from tapered capsules matching every bone segment
    let mut parts = Vec::new();
    for link in &rig.links {
        let (h, t) = rig.bone_segment_world(link.id);
        let d = t - h;
        let len = d.length().max(0.05);
        let mid_pt = (h + t) * 0.5;
        let rot = Quat::from_rotation_arc(Vec3::Z, d / len);
        let r = if link.tags.iter().any(|tg| tg == "trunk") {
            0.10
        } else if link.tags.iter().any(|tg| tg == "branch") {
            0.055
        } else {
            0.032
        };
        parts.push(
            TriMesh::make_capsule(&link.name, r, (len - 0.5 * r).max(0.04), 10, 3, Axis::Z)
                .transformed(&Transform::from_pos_rot(mid_pt, rot)),
        );
    }
    let mut merged = TriMesh::merge_all("tree_mesh", &parts);
    merged.material = MaterialPbr {
        name: "botanical_bark".into(),
        base_color: [0.32, 0.56, 0.34, 1.0],
        metallic: 0.0,
        roughness: 0.78,
    };

    let all_bones: Vec<_> = rig.links.iter().map(|l| l.id).collect();
    let (skinned, _) = bind_geodesic_voxel(&rig, Arc::new(merged), Transform::IDENTITY, &all_bones, gvb_cfg)?;
    rig.skinned_meshes.push(skinned);
    Ok(rig)
}
