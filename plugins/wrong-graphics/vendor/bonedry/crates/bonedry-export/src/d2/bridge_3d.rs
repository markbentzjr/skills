//! Seamless 2D <-> 3D Bridge:
//! - `extrude_rig_2d_to_3d` / `extrude_clip_2d_to_3d`: lifts any `Rig2D`/`Clip2D` into a watertight
//!   3D Z-up `RigGraph`/`Clip` on the XZ plane (with thin Y layer offsets per `z_order`) for `.glb` / USD / Jolteon.
//! - `project_rig_3d_to_2d`: projects an existing 3D `RigGraph` onto the `"xz"` or `"xy"` plane as a `Rig2D`.

use bonedry_core::{
    Clip, Clip2D, JointKind, JointKind2D, Link, Link2D, LinkId, LinkTrack, MassProperties,
    MassProps2D, MaterialPbr, Mesh2D, Quat, Rig2D, RigGraph, Rot2, Shape2D, SkinBinding,
    Transform, Transform2D, TriMesh, Vec2, Vec3,
};
use std::sync::Arc;

/// Extrude a 2D triangulated [`Mesh2D`] into a watertight 3D [`TriMesh`] lying in the XZ plane
/// with thickness `depth` along Y.
#[must_use]
pub fn extrude_mesh2d_to_3d(mesh: &Mesh2D, depth: f64) -> TriMesh {
    let half_d = 0.5 * depth.abs().max(0.004);
    let n = mesh.positions.len();
    if n < 3 || mesh.indices.is_empty() {
        return TriMesh::make_box(&mesh.name, 0.05, depth.max(0.01), 0.05)
            .with_color(mesh.style.fill[0], mesh.style.fill[1], mesh.style.fill[2]);
    }
    let mut positions = Vec::with_capacity(n * 2);
    // Front face at y = -half_d (facing viewer in BoneDry 3D Z-up), back face at y = +half_d
    for &p in &mesh.positions {
        positions.push(Vec3::new(p.x, -half_d, p.y));
    }
    for &p in &mesh.positions {
        positions.push(Vec3::new(p.x, half_d, p.y));
    }

    let mut indices = Vec::with_capacity(mesh.indices.len() * 2 + mesh.outline.len() * 2);
    // Front cap (outward normal -Y)
    for &[a, b, c] in &mesh.indices {
        indices.push([a, b, c]);
    }
    // Back cap (outward normal +Y)
    let off = n as u32;
    for &[a, b, c] in &mesh.indices {
        indices.push([off + a, off + c, off + b]);
    }
    // Side walls along boundary outline indices (match outline points to positions)
    let no = mesh.outline.len();
    if no >= 3 {
        let mut o_idx = Vec::with_capacity(no);
        for &op in &mesh.outline {
            let best = mesh
                .positions
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| a.distance_sq(op).total_cmp(&b.distance_sq(op)))
                .map(|(i, _)| i as u32)
                .unwrap_or(0);
            o_idx.push(best);
        }
        for k in 0..no {
            let u = o_idx[k];
            let v = o_idx[(k + 1) % no];
            if u != v {
                indices.push([u, off + u, off + v]);
                indices.push([u, off + v, v]);
            }
        }
    }

    let mut out = TriMesh::new(&mesh.name, positions, indices);
    out.material = MaterialPbr {
        name: mesh.style.name.clone(),
        base_color: mesh.style.fill,
        metallic: 0.12,
        roughness: 0.55,
    };
    out
}

/// Convert a 2D transform `(x, y, theta, sx, sy)` into a 3D Z-up XZ-plane transform
/// with a subtle `y_layer` offset from `z_order` to prevent Z-fighting in 3D viewers.
#[inline]
#[must_use]
pub fn tf2d_to_3d_xz(tf: &Transform2D, y_layer: f64) -> Transform {
    // 2D CCW rotation in (x, z) corresponds to rotation around -Y in right-handed Z-up!
    Transform {
        pos: Vec3::new(tf.pos.x, y_layer, tf.pos.y),
        rot: Quat::from_axis_angle(-Vec3::Y, tf.rot.angle()),
        scale: Vec3::new(tf.scale.x, 1.0, tf.scale.y),
    }
}

/// Lift any [`Rig2D`] into a 3D Z-up [`RigGraph`] on the XZ plane with extrusion thickness `depth`.
#[must_use]
pub fn extrude_rig_2d_to_3d(rig_2d: &Rig2D, depth: f64) -> RigGraph {
    let depth = depth.abs().max(0.01);
    let layer_step = depth * 0.25;
    let mut rig = RigGraph::new(&rig_2d.name);
    rig.root = rig_2d.root;

    for l in &rig_2d.links {
        // Higher z_order moves slightly toward -Y (closer to 3D front viewer)
        let y_layer = -(l.z_order as f64) * layer_step;
        let mesh_3d = l.mesh.as_ref().map(|m| Arc::new(extrude_mesh2d_to_3d(m, depth)));
        let tf3 = tf2d_to_3d_xz(&l.rest_world, y_layer);
        let bone_tail = l.bone_length.map(|len| Vec3::new(len, 0.0, 0.0));
        rig.links.push(Link {
            id: l.id,
            name: l.name.clone(),
            mesh: mesh_3d,
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            rest_world: tf3,
            bone_tail_local: bone_tail,
            inertial: MassProperties {
                mass: l.inertial.mass,
                volume: l.inertial.area * depth,
                density: l.inertial.density / depth,
                com_local: Vec3::new(l.inertial.com_local.x, 0.0, l.inertial.com_local.y),
                diag_inertia: Vec3::new(l.inertial.inertia_z, l.inertial.inertia_z, l.inertial.inertia_z),
                max_radius_from_com: l.inertial.max_radius_from_com,
                ..MassProperties::default()
            },
            is_static: l.is_static,
            tags: l.tags.clone(),
            skin: SkinBinding::Rigid { link_id: l.id },
        });
    }

    for j in &rig_2d.joints {
        let p_tf = rig_2d.links[j.parent.0].rest_world;
        let anchor_w2 = p_tf.transform_point(j.anchor_parent);
        let y_layer = -(rig_2d.links[j.child.0].z_order as f64) * layer_step;
        let anchor_w3 = Vec3::new(anchor_w2.x, y_layer, anchor_w2.y);
        let (kind3, axis3) = match j.kind {
            JointKind2D::Fixed | JointKind2D::Weld { .. } => (JointKind::Fixed, -Vec3::Y),
            JointKind2D::Revolute { range } => (JointKind::Hinge { axis: -Vec3::Y, range }, -Vec3::Y),
            JointKind2D::Prismatic { axis, range } | JointKind2D::Wheel { axis, range, .. } => {
                let aw = p_tf.rot.rotate(axis);
                let ax3 = Vec3::new(aw.x, 0.0, aw.y).normalize_or_zero();
                (JointKind::Slider { axis: ax3, range }, ax3)
            }
            JointKind2D::Distance { .. } | JointKind2D::Spring { .. } => {
                (JointKind::Hinge { axis: -Vec3::Y, range: None }, -Vec3::Y)
            }
        };
        rig.add_joint_world(&j.name, j.parent, j.child, kind3, anchor_w3, axis3, j.damping);
    }

    rig
}

/// Lift a [`Clip2D`] into a 3D Z-up [`Clip`] matching [`extrude_rig_2d_to_3d`].
#[must_use]
pub fn extrude_clip_2d_to_3d(rig_2d: &Rig2D, clip_2d: &Clip2D, depth: f64) -> Clip {
    let layer_step = depth.abs().max(0.01) * 0.25;
    let mut clip = Clip::new(&clip_2d.name, clip_2d.duration, clip_2d.fps, clip_2d.looped);
    clip.times = clip_2d.times.clone();
    clip.declared_speed_mps = clip_2d.declared_speed_mps;
    clip.max_loop_residual_m = clip_2d.max_loop_residual_m;
    clip.peak_joint_torques = clip_2d.peak_joint_torques.clone();

    for tr in &clip_2d.link_tracks {
        let y_layer = -(rig_2d.links[tr.link_id.0].z_order as f64) * layer_step;
        let mut positions = Vec::with_capacity(tr.positions.len());
        let mut rotations = Vec::with_capacity(tr.angles.len());
        let mut scales = Vec::with_capacity(tr.scales.len());
        let mut prev_q: Option<Quat> = None;
        for i in 0..tr.positions.len() {
            positions.push(Vec3::new(tr.positions[i].x, y_layer, tr.positions[i].y));
            let mut q = Quat::from_axis_angle(-Vec3::Y, tr.angles[i]).normalize();
            if let Some(pq) = prev_q {
                q = q.align_hemisphere(pq);
            }
            prev_q = Some(q);
            rotations.push(q);
            scales.push(Vec3::new(tr.scales[i].x, 1.0, tr.scales[i].y));
        }
        clip.link_tracks.push(LinkTrack {
            link_id: tr.link_id,
            link_name: tr.link_name.clone(),
            positions,
            rotations,
            scales,
        });
    }

    clip
}

/// Project a 3D [`RigGraph`] onto the `"xz"` (side-view) or `"xy"` (top-down) plane as a [`Rig2D`].
#[must_use]
pub fn project_rig_3d_to_2d(rig_3d: &RigGraph, plane: &str) -> Rig2D {
    let use_xy = plane.eq_ignore_ascii_case("xy");
    let proj_pt = |v: Vec3| -> Vec2 {
        if use_xy { Vec2::new(v.x, v.y) } else { Vec2::new(v.x, v.z) }
    };

    let mut rig = Rig2D::new(format!("{}_2d", rig_3d.name));
    rig.root = rig_3d.root;
    rig.gravity = if use_xy { Vec2::ZERO } else { Vec2::new(0.0, -9.81) };

    for l in &rig_3d.links {
        let pos2 = proj_pt(l.rest_world.pos);
        // Extract planar rotation from local +X axis projection
        let x_dir = proj_pt(l.rest_world.transform_dir(Vec3::X));
        let rot2 = if x_dir.length_sq() > 1e-8 {
            Rot2::from_angle(x_dir.angle())
        } else {
            Rot2::IDENTITY
        };
        let rest2 = Transform2D::from_pos_rot(pos2, rot2);

        let (mesh2, colliders) = if let Some(ref m3) = l.mesh {
            let bb = m3.aabb();
            let lo = proj_pt(bb.min);
            let hi = proj_pt(bb.max);
            let sz = (hi - lo).abs().max(Vec2::splat(0.01));
            let center = (lo + hi) * 0.5;
            let c = m3.material.base_color;
            let m2 = Mesh2D::make_rect(&l.name, sz.x, sz.y)
                .with_rgba(c[0], c[1], c[2], c[3])
                .transformed(&Transform2D::from_pos(center));
            let col = Shape2D::Rect { center, half_extents: sz * 0.5 };
            (Some(Arc::new(m2)), vec![col])
        } else {
            (None, Vec::new())
        };

        let bone_len = l.bone_tail_local.map(|t| proj_pt(t).length().max(0.02));
        rig.links.push(Link2D {
            id: l.id,
            name: l.name.clone(),
            mesh: mesh2,
            colliders,
            rest_world: rest2,
            bone_length: bone_len,
            z_order: l.id.0 as i32,
            inertial: MassProps2D {
                mass: l.inertial.mass,
                area: l.inertial.volume.powf(2.0 / 3.0).max(1e-4),
                density: 100.0,
                com_local: proj_pt(l.inertial.com_local),
                inertia_z: l.inertial.diag_inertia.y.max(1e-4),
                max_radius_from_com: l.inertial.max_radius_from_com,
            },
            is_static: l.is_static,
            restitution: 0.2,
            friction: 0.5,
            inherit_rotation: true,
            inherit_scale: true,
            tags: l.tags.clone(),
        });
    }

    for j in &rig_3d.joints {
        let anchor_w3 = rig_3d.links[j.parent.0].rest_world.transform_point(j.anchor_parent);
        let anchor_w2 = proj_pt(anchor_w3);
        let (kind2, axis2) = match j.kind {
            JointKind::Fixed => (JointKind2D::Fixed, Vec2::X),
            JointKind::Hinge { range, .. } => (JointKind2D::Revolute { range }, Vec2::X),
            JointKind::Slider { axis, range } => {
                let aw = proj_pt(rig_3d.links[j.parent.0].rest_world.transform_dir(axis))
                    .normalize_or_zero();
                let aw = if aw.length_sq() < 0.5 { Vec2::X } else { aw };
                (JointKind2D::Prismatic { axis: aw, range }, aw)
            }
            JointKind::Ball { swing_limit, .. } => {
                let range = swing_limit.map(|s| (-s, s));
                (JointKind2D::Revolute { range }, Vec2::X)
            }
        };
        rig.add_joint_world(&j.name, j.parent, j.child, kind2, anchor_w2, axis2, j.damping);
    }

    let _ = LinkId(0);
    rig
}
