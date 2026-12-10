//! Cross-Rig Motion Retargeting (3D -> 3D and 3D -> 2D) with semantic bone aliasing
//! (BoneDry / Mixamo / UE5 Mannequin / Unity Humanoid), height-proportional root scaling,
//! and automatic stance foot ground-clamping.

use bonedry_core::{
    Clip, Clip2D, LinkId, LinkTrack, LinkTrack2D, Quat, Rig2D, RigGraph, Transform, Transform2D,
    Vec2, Vec3,
};
use std::collections::HashMap;

/// Normalize BoneDry, Mixamo, UE5 Mannequin, and Unity Humanoid bone names into canonical roles.
#[must_use]
pub fn canonical_bone_role(raw: &str) -> Option<&'static str> {
    let s = raw
        .trim()
        .strip_prefix("mixamorig:")
        .or_else(|| raw.trim().strip_prefix("mixamorig_"))
        .unwrap_or(raw.trim())
        .to_ascii_lowercase();
    match s.as_str() {
        "pelvis" | "hips" | "hip" => Some("pelvis"),
        "spine" | "spine_01" | "spine1" | "torso" => Some("spine"),
        "chest" | "spine_02" | "spine_03" | "spine2" | "upperchest" => Some("chest"),
        "neck" | "neck_01" => Some("neck"),
        "head" => Some("head"),
        "thigh_l" | "leftupleg" | "leftupperleg" | "upperleg_l" => Some("thigh_L"),
        "shin_l" | "calf_l" | "leftleg" | "leftlowerleg" | "lowerleg_l" => Some("shin_L"),
        "foot_l" | "leftfoot" => Some("foot_L"),
        "thigh_r" | "rightupleg" | "rightupperleg" | "upperleg_r" => Some("thigh_R"),
        "shin_r" | "calf_r" | "rightleg" | "rightlowerleg" | "lowerleg_r" => Some("shin_R"),
        "foot_r" | "rightfoot" => Some("foot_R"),
        "upper_arm_l" | "upperarm_l" | "leftarm" | "leftupperarm" => Some("upper_arm_L"),
        "forearm_l" | "lowerarm_l" | "leftforearm" | "leftlowerarm" => Some("forearm_L"),
        "hand_l" | "lefthand" => Some("hand_L"),
        "upper_arm_r" | "upperarm_r" | "rightarm" | "rightupperarm" => Some("upper_arm_R"),
        "forearm_r" | "lowerarm_r" | "rightforearm" | "rightlowerarm" => Some("forearm_R"),
        "hand_r" | "righthand" => Some("hand_R"),
        "tail_1" | "tail1" => Some("tail_1"),
        "tail_2" | "tail2" => Some("tail_2"),
        _ => None,
    }
}

fn find_hip_height_3d(rig: &RigGraph) -> f64 {
    let hip_z = rig
        .links
        .iter()
        .find(|l| canonical_bone_role(&l.name) == Some("pelvis"))
        .map(|l| l.rest_world.pos.z)
        .unwrap_or_else(|| rig.links.get(rig.root.0).map(|l| l.rest_world.pos.z).unwrap_or(0.9));
    let min_z = rig
        .links
        .iter()
        .map(|l| l.rest_world.pos.z)
        .fold(f64::INFINITY, f64::min);
    (hip_z - min_z.min(0.0)).max(0.15)
}

fn find_hip_height_2d(rig: &Rig2D) -> f64 {
    let hip_y = rig
        .links
        .iter()
        .find(|l| canonical_bone_role(&l.name) == Some("pelvis"))
        .map(|l| l.rest_world.pos.y)
        .unwrap_or_else(|| rig.links.get(rig.root.0).map(|l| l.rest_world.pos.y).unwrap_or(0.9));
    let min_y = rig
        .links
        .iter()
        .map(|l| l.rest_world.pos.y)
        .fold(f64::INFINITY, f64::min);
    (hip_y - min_y.min(0.0)).max(0.15)
}

/// Retarget a 3D `src_clip` authored on `src_rig` onto a differently proportioned `dst_rig`.
/// Preserves rest-pose basis differences via world-delta rotation transfer, scales root translation
/// by leg-height proportion ratio, and clamps feet cleanly to ground when `foot_lock` is true.
#[must_use]
pub fn retarget_clip_3d(
    src_rig: &RigGraph,
    src_clip: &Clip,
    dst_rig: &RigGraph,
    name: impl Into<String>,
    foot_lock: bool,
) -> Clip {
    let mut out = Clip::new(name, src_clip.duration, src_clip.fps, src_clip.looped);
    out.times = src_clip.times.clone();
    out.events = src_clip.events.clone();
    out.root_motion_mode = src_clip.root_motion_mode;

    let nf = out.times.len();
    if nf == 0 || dst_rig.links.is_empty() {
        return out;
    }

    // Build source lookup by exact name & canonical role
    let mut src_by_name: HashMap<String, usize> = HashMap::new();
    let mut src_by_role: HashMap<&'static str, usize> = HashMap::new();
    for (ti, tr) in src_clip.link_tracks.iter().enumerate() {
        src_by_name.insert(tr.link_name.to_ascii_lowercase(), ti);
        if let Some(role) = canonical_bone_role(&tr.link_name) {
            src_by_role.entry(role).or_insert(ti);
        }
    }

    let dst_n = dst_rig.links.len();
    let mut parent_of: Vec<Option<LinkId>> = vec![None; dst_n];
    for j in &dst_rig.joints {
        if !j.is_loop_closure {
            parent_of[j.child.0] = Some(j.parent);
        }
    }

    let match_src: Vec<Option<usize>> = dst_rig
        .links
        .iter()
        .map(|dl| {
            src_by_name
                .get(&dl.name.to_ascii_lowercase())
                .copied()
                .or_else(|| {
                    canonical_bone_role(&dl.name).and_then(|r| src_by_role.get(r).copied())
                })
        })
        .collect();

    let scale_ratio = (find_hip_height_3d(dst_rig) / find_hip_height_3d(src_rig)).clamp(0.2, 5.0);
    if let Some(spd) = src_clip.declared_speed_mps {
        out.declared_speed_mps = Some(spd * scale_ratio);
    }

    let mut tracks: Vec<LinkTrack> = dst_rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(nf),
            rotations: Vec::with_capacity(nf),
            scales: Vec::with_capacity(nf),
        })
        .collect();

    for fi in 0..nf {
        // Compute world rotation delta for each matched link from source frame `fi`
        let mut world = vec![Transform::IDENTITY; dst_n];
        let mut done = vec![false; dst_n];

        #[allow(clippy::too_many_arguments)]
        fn eval_dst(
            id: LinkId,
            fi: usize,
            scale_ratio: f64,
            src_rig: &RigGraph,
            src_clip: &Clip,
            dst_rig: &RigGraph,
            parent_of: &[Option<LinkId>],
            match_src: &[Option<usize>],
            world: &mut [Transform],
            done: &mut [bool],
        ) {
            if done[id.0] {
                return;
            }
            let dst_rest = dst_rig.links[id.0].rest_world;
            let src_delta_rot = match_src[id.0].map(|si| {
                let tr = &src_clip.link_tracks[si];
                let src_rest_r = src_rig
                    .links
                    .get(tr.link_id.0)
                    .map(|l| l.rest_world.rot)
                    .unwrap_or(Quat::IDENTITY);
                tr.rotations[fi].mul(src_rest_r.conjugate()).normalize()
            });

            let tf = if let Some(pid) = parent_of[id.0] {
                eval_dst(
                    pid,
                    fi,
                    scale_ratio,
                    src_rig,
                    src_clip,
                    dst_rig,
                    parent_of,
                    match_src,
                    world,
                    done,
                );
                let p_rest = dst_rig.links[pid.0].rest_world;
                let rel_pos_local = p_rest.inverse_rigid().transform_point(dst_rest.pos);
                let pos = world[pid.0].transform_point(rel_pos_local);
                let rot = if let Some(dq_w) = src_delta_rot {
                    dq_w.mul(dst_rest.rot).normalize()
                } else {
                    let p_dq = world[pid.0].rot.mul(p_rest.rot.conjugate()).normalize();
                    p_dq.mul(dst_rest.rot).normalize()
                };
                Transform {
                    pos,
                    rot,
                    scale: dst_rest.scale,
                }
            } else {
                let dp = match_src[id.0]
                    .map(|si| {
                        let tr = &src_clip.link_tracks[si];
                        let src_rest_p = src_rig
                            .links
                            .get(tr.link_id.0)
                            .map(|l| l.rest_world.pos)
                            .unwrap_or(tr.positions[0]);
                        (tr.positions[fi] - src_rest_p) * scale_ratio
                    })
                    .unwrap_or(Vec3::ZERO);
                let rot = src_delta_rot
                    .map(|dq| dq.mul(dst_rest.rot).normalize())
                    .unwrap_or(dst_rest.rot);
                Transform {
                    pos: dst_rest.pos + dp,
                    rot,
                    scale: dst_rest.scale,
                }
            };
            world[id.0] = tf;
            done[id.0] = true;
        }

        for i in 0..dst_n {
            eval_dst(
                LinkId(i),
                fi,
                scale_ratio,
                src_rig,
                src_clip,
                dst_rig,
                &parent_of,
                &match_src,
                &mut world,
                &mut done,
            );
        }

        if foot_lock {
            let mut lift = 0.0_f64;
            for l in &dst_rig.links {
                if l.name.contains("foot") || l.tags.iter().any(|t| t.contains("foot")) {
                    let rz = l.rest_world.pos.z;
                    if world[l.id.0].pos.z < rz {
                        lift = lift.max(rz - world[l.id.0].pos.z);
                    }
                }
            }
            if lift > 0.0 {
                for p in &mut world {
                    p.pos.z += lift;
                }
            }
        }

        for (tr, tf) in tracks.iter_mut().zip(world.iter()) {
            tr.positions.push(tf.pos);
            tr.rotations.push(tf.rot);
            tr.scales.push(tf.scale);
        }
    }

    out.link_tracks = tracks;
    out
}

/// Retarget a 3D `src_clip` onto a 2D side-scroller `dst_rig` (`+X` forward, `+Y` up)
/// by projecting 3D Y-axis pitch deltas & XZ root motion proportionally onto the 2D skeleton.
#[must_use]
pub fn retarget_clip_3d_to_2d(
    src_rig: &RigGraph,
    src_clip: &Clip,
    dst_rig: &Rig2D,
    name: impl Into<String>,
) -> Clip2D {
    let mut out = Clip2D::new(name, src_clip.duration, src_clip.fps, src_clip.looped);
    out.times = src_clip.times.clone();
    out.events = src_clip.events.clone();
    out.root_motion_mode = src_clip.root_motion_mode;

    let nf = out.times.len();
    if nf == 0 || dst_rig.links.is_empty() {
        return out;
    }

    let mut src_by_role: HashMap<&'static str, usize> = HashMap::new();
    for (ti, tr) in src_clip.link_tracks.iter().enumerate() {
        if let Some(role) = canonical_bone_role(&tr.link_name) {
            src_by_role.entry(role).or_insert(ti);
        }
    }

    let dst_n = dst_rig.links.len();
    let mut parent_of: Vec<Option<LinkId>> = vec![None; dst_n];
    for j in &dst_rig.joints {
        if !j.is_loop_closure {
            parent_of[j.child.0] = Some(j.parent);
        }
    }
    let scale_ratio = (find_hip_height_2d(dst_rig) / find_hip_height_3d(src_rig)).clamp(0.2, 5.0);
    if let Some(spd) = src_clip.declared_speed_mps {
        out.declared_speed_mps = Some(spd * scale_ratio);
    }

    let mut tracks: Vec<LinkTrack2D> = dst_rig
        .links
        .iter()
        .map(|l| LinkTrack2D {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(nf),
            angles: Vec::with_capacity(nf),
            scales: Vec::with_capacity(nf),
            shears: Vec::with_capacity(nf),
        })
        .collect();

    for fi in 0..nf {
        let mut world = vec![Transform2D::IDENTITY; dst_n];
        let mut done = vec![false; dst_n];

        #[allow(clippy::too_many_arguments)]
        fn eval_2d(
            id: LinkId,
            fi: usize,
            scale_ratio: f64,
            src_rig: &RigGraph,
            src_clip: &Clip,
            dst_rig: &Rig2D,
            parent_of: &[Option<LinkId>],
            src_by_role: &HashMap<&'static str, usize>,
            world: &mut [Transform2D],
            done: &mut [bool],
        ) {
            if done[id.0] {
                return;
            }
            let dl = &dst_rig.links[id.0];
            let role = canonical_bone_role(&dl.name);
            let src_idx = role.and_then(|r| src_by_role.get(r).copied());

            let pitch_delta = src_idx.map(|si| {
                let tr = &src_clip.link_tracks[si];
                let sr = src_rig
                    .links
                    .get(tr.link_id.0)
                    .map(|l| l.rest_world.rot)
                    .unwrap_or(Quat::IDENTITY);
                let mut dq = tr.rotations[fi].mul(sr.conjugate()).normalize();
                if dq.w < 0.0 {
                    dq = Quat::from_xyzw(-dq.x, -dq.y, -dq.z, -dq.w);
                }
                let v = Vec3::new(dq.x, dq.y, dq.z);
                let s = v.length();
                let (axis, ang) = if s > 1e-8 {
                    (v / s, 2.0 * s.atan2(dq.w))
                } else {
                    (Vec3::Z, 0.0)
                };
                // Project Z-up 3D pitch about +Y onto 2D CCW angle (-pitch)
                -(axis.y * ang)
            });

            let tf = if let Some(pid) = parent_of[id.0] {
                eval_2d(
                    pid,
                    fi,
                    scale_ratio,
                    src_rig,
                    src_clip,
                    dst_rig,
                    parent_of,
                    src_by_role,
                    world,
                    done,
                );
                let p_rest = dst_rig.links[pid.0].rest_world;
                let rel_pos = p_rest.inverse().transform_point(dl.rest_world.pos);
                let pos = world[pid.0].transform_point(rel_pos);
                let ang = if let Some(da) = pitch_delta {
                    dl.rest_world.rot.angle() + da
                } else {
                    let p_da = world[pid.0].rot.angle() - p_rest.rot.angle();
                    dl.rest_world.rot.angle() + p_da
                };
                Transform2D::from_pos_angle(pos, ang)
            } else {
                let dp = src_idx
                    .map(|si| {
                        let tr = &src_clip.link_tracks[si];
                        let sp0 = src_rig
                            .links
                            .get(tr.link_id.0)
                            .map(|l| l.rest_world.pos)
                            .unwrap_or(tr.positions[0]);
                        let d3 = (tr.positions[fi] - sp0) * scale_ratio;
                        Vec2::new(d3.x, d3.z)
                    })
                    .unwrap_or(Vec2::ZERO);
                let ang = dl.rest_world.rot.angle() + pitch_delta.unwrap_or(0.0);
                Transform2D::from_pos_angle(dl.rest_world.pos + dp, ang)
            };
            world[id.0] = tf;
            done[id.0] = true;
        }

        for i in 0..dst_n {
            eval_2d(
                LinkId(i),
                fi,
                scale_ratio,
                src_rig,
                src_clip,
                dst_rig,
                &parent_of,
                &src_by_role,
                &mut world,
                &mut done,
            );
        }

        // Ground-clamp 2D feet cleanly
        let mut lift = 0.0_f64;
        for l in &dst_rig.links {
            if l.name.contains("foot") || l.tags.iter().any(|t| t.contains("foot")) {
                let ry = l.rest_world.pos.y;
                if world[l.id.0].pos.y < ry {
                    lift = lift.max(ry - world[l.id.0].pos.y);
                }
            }
        }
        if lift > 0.0 {
            for p in &mut world {
                p.pos.y += lift;
            }
        }

        for (tr, tf) in tracks.iter_mut().zip(world.iter()) {
            tr.positions.push(tf.pos);
            tr.angles.push(tf.rot.angle());
            tr.scales.push(tf.scale);
            tr.shears.push(tf.shear);
        }
    }

    out.link_tracks = tracks;
    out
}
