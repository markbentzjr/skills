//! Canonical lossless BoneDry 2D IR + Clip JSON exporter (`.bd2d.json`).

use bonedry_core::{Clip2D, Rig2D};
use serde_json::json;

/// Serialize a [`Rig2D`] (including full meshes, colliders, joints, constraints, skinned meshes)
/// and optional [`Clip2D`] into a lossless `.bd2d.json` document.
pub fn export_bd2d_json_bytes(rig: &Rig2D, clip: Option<&Clip2D>) -> Result<Vec<u8>, String> {
    let links_json: Vec<_> = rig
        .links
        .iter()
        .map(|l| {
            json!({
                "id": l.id.0,
                "name": l.name,
                "rest_world": l.rest_world,
                "bone_length": l.bone_length,
                "z_order": l.z_order,
                "is_static": l.is_static,
                "restitution": l.restitution,
                "friction": l.friction,
                "inherit_rotation": l.inherit_rotation,
                "inherit_scale": l.inherit_scale,
                "tags": l.tags,
                "inertial": l.inertial,
                "colliders": l.colliders,
                "mesh": l.mesh.as_deref(),
            })
        })
        .collect();

    let skinned_json: Vec<_> = rig
        .skinned_meshes
        .iter()
        .map(|sm| {
            json!({
                "name": sm.name,
                "rest_world": sm.rest_world,
                "joint_links": sm.joint_links,
                "inverse_bind_transforms": sm.inverse_bind_transforms,
                "joints": sm.joints,
                "weights": sm.weights,
                "z_order": sm.z_order,
                "deform_mode": sm.deform_mode,
                "mesh": sm.mesh.as_ref(),
            })
        })
        .collect();

    let doc = json!({
        "schema": "bonedry-2d-v1",
        "coords": "rh-yup-meters-ccw-rad",
        "rig": {
            "name": rig.name,
            "root": rig.root.0,
            "ppu": rig.ppu,
            "gravity": rig.gravity,
            "ground_y": rig.ground_y,
            "ground_friction": rig.ground_friction,
            "ground_restitution": rig.ground_restitution,
            "links": links_json,
            "joints": rig.joints,
            "equalities": rig.equalities,
            "ik_constraints": rig.ik_constraints,
            "path_constraints": rig.path_constraints,
            "transform_constraints": rig.transform_constraints,
            "skinned_meshes": skinned_json,
        },
        "clip": clip,
    });

    serde_json::to_vec_pretty(&doc).map_err(|e| format!("failed to serialize .bd2d.json: {e}"))
}
