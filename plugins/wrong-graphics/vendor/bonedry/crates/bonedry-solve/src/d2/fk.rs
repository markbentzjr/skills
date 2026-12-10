use bonedry_core::d2::angle_diff;
use bonedry_core::{JointId, JointKind2D, LinkId, Rig2D, Rot2, Transform2D, Vec2};
use std::collections::{HashMap, VecDeque};

/// Active 1-DOF joint coordinate along a 2D kinematic tree.
#[derive(Debug, Clone, Copy)]
pub struct ChainDof2D {
    pub joint_id: JointId,
    pub parent: LinkId,
    pub child: LinkId,
    pub is_prismatic: bool,
    pub range: Option<(f64, f64)>,
}

/// Evaluate exact spanning-tree Forward Kinematics in `SE(2)` for a [`Rig2D`].
/// `joint_values` maps `JointId -> f64` (radians for revolute, meters for prismatic).
#[must_use]
pub fn evaluate_fk_2d(
    rig: &Rig2D,
    root_pose: Option<Transform2D>,
    joint_values: &HashMap<JointId, f64>,
) -> Vec<Transform2D> {
    let n = rig.links.len();
    let mut poses: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
    if n == 0 {
        return poses;
    }
    if let Some(rp) = root_pose {
        poses[rig.root.0] = rp;
    }

    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut children_of: Vec<Vec<JointId>> = vec![Vec::new(); n];
    for jid in tree_joints {
        let j = &rig.joints[jid.0];
        children_of[j.parent.0].push(jid);
    }

    let mut queue = VecDeque::new();
    queue.push_back(rig.root);

    while let Some(u) = queue.pop_front() {
        let p_pose = poses[u.0];
        for &jid in &children_of[u.0] {
            let j = &rig.joints[jid.0];
            let child_link = &rig.links[j.child.0];
            let mut q = joint_values.get(&jid).copied().unwrap_or(0.0);

            let child_pose = match j.kind {
                JointKind2D::Fixed | JointKind2D::Weld { .. } => {
                    let anchor_w = p_pose.transform_point(j.anchor_parent);
                    let rot = if child_link.inherit_rotation {
                        p_pose.rot.mul(Rot2::from_angle(j.rest_rel_angle)).normalize()
                    } else {
                        child_link.rest_world.rot
                    };
                    let scale = if child_link.inherit_scale {
                        p_pose.scale.comp_mul(child_link.rest_world.scale)
                    } else {
                        child_link.rest_world.scale
                    };
                    let pos = anchor_w - rot.rotate(j.anchor_child.comp_mul(scale));
                    Transform2D { pos, rot, scale, shear: child_link.rest_world.shear }
                }
                JointKind2D::Revolute { range } => {
                    if let Some((lo, hi)) = range {
                        q = q.clamp(lo, hi);
                    }
                    let anchor_w = p_pose.transform_point(j.anchor_parent);
                    let base_rot = if child_link.inherit_rotation {
                        p_pose.rot.mul(Rot2::from_angle(j.rest_rel_angle))
                    } else {
                        child_link.rest_world.rot
                    };
                    let rot = base_rot.mul(Rot2::from_angle(q)).normalize();
                    let scale = if child_link.inherit_scale {
                        p_pose.scale.comp_mul(child_link.rest_world.scale)
                    } else {
                        child_link.rest_world.scale
                    };
                    let pos = anchor_w - rot.rotate(j.anchor_child.comp_mul(scale));
                    Transform2D { pos, rot, scale, shear: child_link.rest_world.shear }
                }
                JointKind2D::Prismatic { axis, range }
                | JointKind2D::Wheel { axis, range, .. } => {
                    if let Some((lo, hi)) = range {
                        q = q.clamp(lo, hi);
                    }
                    let anchor_w = p_pose.transform_point(j.anchor_parent);
                    let axis_w = p_pose.rot.rotate(axis).normalize_or_zero();
                    let rot = if child_link.inherit_rotation {
                        p_pose.rot.mul(Rot2::from_angle(j.rest_rel_angle)).normalize()
                    } else {
                        child_link.rest_world.rot
                    };
                    let scale = if child_link.inherit_scale {
                        p_pose.scale.comp_mul(child_link.rest_world.scale)
                    } else {
                        child_link.rest_world.scale
                    };
                    let pos = anchor_w + axis_w * q - rot.rotate(j.anchor_child.comp_mul(scale));
                    Transform2D { pos, rot, scale, shear: child_link.rest_world.shear }
                }
                JointKind2D::Distance { .. } | JointKind2D::Spring { .. } => {
                    let anchor_w = p_pose.transform_point(j.anchor_parent);
                    let rot = p_pose.rot.mul(Rot2::from_angle(j.rest_rel_angle + q)).normalize();
                    let pos = anchor_w - rot.rotate(j.anchor_child);
                    Transform2D { pos, rot, scale: child_link.rest_world.scale, shear: Vec2::ZERO }
                }
            };

            poses[j.child.0] = child_pose;
            queue.push_back(j.child);
        }
    }

    poses
}

/// Extract current scalar joint values from a full set of world `poses` relative to rest pose.
#[must_use]
pub fn extract_joint_values_2d(rig: &Rig2D, poses: &[Transform2D]) -> HashMap<JointId, f64> {
    let mut map = HashMap::with_capacity(rig.joints.len());
    for j in &rig.joints {
        let pp = poses[j.parent.0];
        let cp = poses[j.child.0];
        let val = match j.kind {
            JointKind2D::Revolute { .. } => {
                let rel = angle_diff(pp.rot.angle(), cp.rot.angle());
                angle_diff(j.rest_rel_angle, rel)
            }
            JointKind2D::Prismatic { axis, .. } | JointKind2D::Wheel { axis, .. } => {
                let a_p = pp.transform_point(j.anchor_parent);
                let a_c = cp.transform_point(j.anchor_child);
                let axis_w = pp.rot.rotate(axis).normalize_or_zero();
                (a_c - a_p).dot(axis_w)
            }
            _ => 0.0,
        };
        map.insert(j.id, val);
    }
    map
}

/// Collect active 1-DOF spanning-tree joints on the path from `rig.root` to `target_link`.
#[must_use]
pub fn active_chain_dofs_2d(rig: &Rig2D, target_link: LinkId) -> Vec<ChainDof2D> {
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_joint: HashMap<LinkId, JointId> = HashMap::new();
    for jid in tree_joints {
        parent_joint.insert(rig.joints[jid.0].child, jid);
    }

    let mut path_joints = Vec::new();
    let mut cur = target_link;
    let mut guard = rig.links.len() + 2;
    while cur != rig.root && guard > 0 {
        guard -= 1;
        if let Some(&jid) = parent_joint.get(&cur) {
            path_joints.push(jid);
            cur = rig.joints[jid.0].parent;
        } else {
            break;
        }
    }
    path_joints.reverse();

    let mut dofs = Vec::new();
    for jid in path_joints {
        let j = &rig.joints[jid.0];
        match j.kind {
            JointKind2D::Revolute { range } => dofs.push(ChainDof2D {
                joint_id: jid,
                parent: j.parent,
                child: j.child,
                is_prismatic: false,
                range,
            }),
            JointKind2D::Prismatic { range, .. } => dofs.push(ChainDof2D {
                joint_id: jid,
                parent: j.parent,
                child: j.child,
                is_prismatic: true,
                range,
            }),
            _ => {}
        }
    }
    dofs
}
