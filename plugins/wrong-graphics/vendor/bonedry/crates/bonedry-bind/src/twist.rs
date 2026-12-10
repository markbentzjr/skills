use bonedry_core::{Clip, LinkId, LinkTrack, Quat, RigGraph, Transform, Vec3};

#[derive(Debug, Clone)]
pub struct TwistBakeSpec {
    pub limb_link: LinkId,
    /// Number of twist bones to distribute along the limb (typically 2 or 3).
    pub count: usize,
}

/// Automatically insert `K` twist bones along `limb_link` using exact Swing-Twist quaternion
/// decomposition (`Quat::swing_twist`), updating both `SkinnedMesh` weights and an optional `Clip`
/// so LBS-only engines (Three.js, Godot, Unity, UE5) eliminate candy-wrapper twist collapse.
pub fn bake_twist_bones(
    rig: &mut RigGraph,
    clip: Option<&mut Clip>,
    spec: &TwistBakeSpec,
) -> Result<Vec<LinkId>, String> {
    let k = spec.count.clamp(1, 6);
    if spec.limb_link.0 >= rig.links.len() {
        return Err("invalid limb_link for twist baking".into());
    }

    let (head_w, tail_w) = rig.bone_segment_world(spec.limb_link);
    let limb_vec = tail_w - head_w;
    let limb_len = limb_vec.length().max(1e-5);
    let limb_dir_w = limb_vec / limb_len;
    let limb_name = rig.links[spec.limb_link.0].name.clone();
    let limb_rest = rig.links[spec.limb_link.0].rest_world;

    // Find parent link of `limb_link` (if any) so twist is measured relative to parent!
    let parent_link = rig
        .joints
        .iter()
        .find(|j| j.child == spec.limb_link && !j.is_loop_closure)
        .map(|j| j.parent);

    // 1. Insert K twist bone links along the limb segment
    let mut twist_ids = Vec::with_capacity(k);
    for idx in 0..k {
        let frac0 = (idx as f64) / (k as f64);
        let frac1 = ((idx + 1) as f64) / (k as f64);
        let h = head_w.lerp(tail_w, frac0);
        let t = head_w.lerp(tail_w, frac1);
        let tid = rig.add_bone_world(
            format!("{limb_name}_twist_{}", idx + 1),
            Some(spec.limb_link),
            h,
            t,
            Some("twist".into()),
        );
        twist_ids.push(tid);
    }

    // 2. Re-distribute skin weights on `limb_link` across the K twist bones by projection u in [0, 1]
    for sm in &mut rig.skinned_meshes {
        let Some(limb_slot) = sm.joint_links.iter().position(|&id| id == spec.limb_link) else {
            continue;
        };
        let base_slot = sm.joint_links.len();
        for &tid in &twist_ids {
            sm.joint_links.push(tid);
            let ibm = rig.links[tid.0]
                .rest_world
                .inverse_rigid()
                .compose(&sm.rest_world);
            sm.inverse_bind_transforms.push(ibm);
        }

        for vi in 0..sm.mesh.positions.len() {
            let mut slot_idx = None;
            for s in 0..4 {
                if sm.joints[vi][s] as usize == limb_slot && sm.weights[vi][s] > 1e-5 {
                    slot_idx = Some(s);
                    break;
                }
            }
            let Some(s) = slot_idx else {
                continue;
            };
            let v_world = sm.rest_world.transform_point(sm.mesh.positions[vi]);
            let u = ((v_world - head_w).dot(limb_dir_w) / limb_len).clamp(0.0, 0.9999);
            let bin = ((u * (k as f64)).floor() as usize).min(k - 1);
            sm.joints[vi][s] = (base_slot + bin) as u16;
        }
    }

    // 3. If a Clip is provided, bake exact fractional Swing-Twist rotations onto each twist bone track!
    if let Some(c) = clip {
        let n_frames = c.num_frames();
        let limb_axis_local = limb_rest
            .inverse_rigid()
            .transform_dir(limb_dir_w)
            .normalize_or_zero();

        let parent_rest_rot = parent_link
            .map(|pid| rig.links[pid.0].rest_world.rot)
            .unwrap_or(Quat::IDENTITY);
        let rest_rel = parent_rest_rot.conjugate().mul(limb_rest.rot).normalize();

        let mut new_tracks: Vec<LinkTrack> = twist_ids
            .iter()
            .map(|&tid| LinkTrack {
                link_id: tid,
                link_name: rig.links[tid.0].name.clone(),
                positions: Vec::with_capacity(n_frames),
                rotations: Vec::with_capacity(n_frames),
                scales: vec![Vec3::ONE; n_frames],
            })
            .collect();

        for fi in 0..n_frames {
            let t = c.times[fi];
            let limb_tf = c
                .sample_link_pose(spec.limb_link, t)
                .unwrap_or(limb_rest);
            let parent_rot = parent_link
                .and_then(|pid| c.sample_link_pose(pid, t))
                .map(|tf| tf.rot)
                .unwrap_or(parent_rest_rot);

            // Local rotation delta of `limb_link` relative to its rest pose in parent frame
            let cur_rel = parent_rot.conjugate().mul(limb_tf.rot).normalize();
            let delta_local = rest_rel.conjugate().mul(cur_rel).normalize();
            let (q_swing, q_twist) = delta_local.swing_twist(limb_axis_local);
            let twist_vec = q_twist.log_so3();

            for (idx, &tid) in twist_ids.iter().enumerate() {
                let frac = ((idx + 1) as f64) / ((k + 1) as f64);
                let q_partial_twist = Quat::exp_so3(twist_vec * frac);
                let twist_world_rot = parent_rot
                    .mul(rest_rel)
                    .mul(q_swing)
                    .mul(q_partial_twist)
                    .normalize();
                let rel_offset = limb_rest.inverse_rigid().transform_point(rig.links[tid.0].rest_world.pos);
                let pos_w = limb_tf.transform_point(rel_offset);

                let tr = &mut new_tracks[idx];
                let aligned_rot = if let Some(&prev) = tr.rotations.last() {
                    twist_world_rot.align_hemisphere(prev)
                } else {
                    twist_world_rot
                };
                tr.positions.push(pos_w);
                tr.rotations.push(aligned_rot);
            }
        }

        // Preserve any existing tracks & append twist bone tracks
        let _ = Transform::IDENTITY;
        c.link_tracks.extend(new_tracks);
    }

    Ok(twist_ids)
}
