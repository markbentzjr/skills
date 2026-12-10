use crate::spring::spring_follow_quat;
use bonedry_core::{Clip, LinkId, LinkTrack, Quat, RigGraph, Transform, Vec3};
use bonedry_solve::solve_two_bone_ik;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Bollo (2017) quintic polynomial inertialization config.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InertializerConfig {
    pub duration_s: f64,
}

impl Default for InertializerConfig {
    fn default() -> Self {
        Self { duration_s: 0.25 }
    }
}

/// Overgrowth (Rosen, GDC 2014) surveyor-wheel stride-synced locomotion config.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StrideWheelConfig {
    pub stride_length_m: f64,
    pub speed_mps: f64,
    pub step_height_m: f64,
    pub lean_gain: f64,
    pub bounce_m: f64,
    pub arm_swing_rad: f64,
    /// Optional Rain World one-way secondary spring halflife for `tail`-tagged chains.
    pub secondary_halflife: f64,
}

impl Default for StrideWheelConfig {
    fn default() -> Self {
        Self {
            stride_length_m: 0.90,
            speed_mps: 1.20,
            step_height_m: 0.11,
            lean_gain: 0.10,
            bounce_m: 0.032,
            arm_swing_rad: 0.42,
            secondary_halflife: 0.09,
        }
    }
}

/// Exact C^2 quintic Hermite interpolation on `s in [0, 1]` matching endpoint positions & slopes
/// with zero second derivatives (`p''(0) = p''(1) = 0`) for jerk-free stance/swing transitions.
#[inline]
fn quintic_hermite(p0: f64, m0: f64, p1: f64, m1: f64, s: f64) -> f64 {
    let s2 = s * s;
    let s3 = s2 * s;
    let s4 = s3 * s;
    let s5 = s4 * s;
    let h00 = 1.0 - 10.0 * s3 + 15.0 * s4 - 6.0 * s5;
    let h10 = s - 6.0 * s3 + 8.0 * s4 - 3.0 * s5;
    let h01 = 10.0 * s3 - 15.0 * s4 + 6.0 * s5;
    let h11 = -4.0 * s3 + 7.0 * s4 - 3.0 * s5;
    h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1
}

/// Compute bone world orientation aligning its local rest direction `(tail - head)` to `new_dir`.
fn align_bone_rot(rest_rot: Quat, rest_dir_world: Vec3, new_dir_world: Vec3) -> Quat {
    let dq = Quat::from_rotation_arc(rest_dir_world, new_dir_world);
    dq.mul(rest_rot).normalize()
}

/// Overgrowth-style surveyor-wheel stride-synced locomotion generator driven by Spore semantic bone
/// tags (`pelvis`, `spine`, `chest`, `head`, `leg_L`/`leg_R`, `foot_L`/`foot_R`, `arm_L`/`arm_R`, `tail`).
///
/// During stance phase (`u in [0, 0.5]`), every planted foot translates backward at **exact `-speed_mps`**
/// relative to the character frame — guaranteeing **zero travel-cancelled foot sliding** at any velocity!
pub fn generate_walk_cycle(
    rig: &RigGraph,
    name: impl Into<String>,
    fps: f64,
    cfg: &StrideWheelConfig,
) -> Clip {
    let speed = cfg.speed_mps.max(0.1);
    let stride = cfg.stride_length_m.max(0.2);
    // Surveyor-wheel exact cycle period: T = stride_length / speed
    let duration = stride / speed;
    let mut clip = Clip::new(name, duration, fps, true);
    clip.declared_speed_mps = Some(speed);

    let n = clip.num_frames();
    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(n),
            rotations: Vec::with_capacity(n),
            scales: Vec::with_capacity(n),
        })
        .collect();

    // Identify semantic skeletal links (Spore morphology-independent discovery)
    let pelvis_id = rig.links_with_tag("pelvis").first().copied().unwrap_or(rig.root);
    let leg_l = rig.links_with_tag("leg_L");
    let leg_r = rig.links_with_tag("leg_R");
    let foot_l = rig.links_with_tag("foot_L").first().copied();
    let foot_r = rig.links_with_tag("foot_R").first().copied();
    let arm_l = rig.links_with_tag("arm_L");
    let arm_r = rig.links_with_tag("arm_R");
    let spine_ids = rig.links_with_tag("spine");
    let chest_ids = rig.links_with_tag("chest");
    let head_ids = rig.links_with_tag("head");
    let tail_ids = rig.links_with_tag("tail");

    // Precompute rest bone segments
    let rest_segs: Vec<(Vec3, Vec3)> = rig
        .links
        .iter()
        .map(|l| rig.bone_segment_world(l.id))
        .collect();

    // Precompute stance distance = 0.5 * stride (duty factor beta = 0.5)
    let stance_dist = 0.5 * stride;
    let stance_dur = 0.5 * duration;
    let swing_dur = 0.5 * duration;
    // Derivative wrt normalized swing phase `s in [0, 1]` at liftoff & touchdown: dx/ds = -speed * swing_dur
    let end_slope = -speed * swing_dur;

    let foot_target = |rest_ankle: Vec3, phase_u: f64| -> Vec3 {
        let u = phase_u.rem_euclid(1.0);
        if u < 0.5 {
            // Stance phase: constant ground Z, exact constant backward velocity `-speed`
            let s = u / 0.5;
            let x = rest_ankle.x + 0.5 * stance_dist - speed * (stance_dur * s);
            Vec3::new(x, rest_ankle.y, rest_ankle.z)
        } else {
            // Swing phase: C^2 quintic Hermite horizontal arc + smooth low-harmonic sin^2 lift
            let s = (u - 0.5) / 0.5;
            let x0 = rest_ankle.x - 0.5 * stance_dist;
            let x1 = rest_ankle.x + 0.5 * stance_dist;
            let x = quintic_hermite(x0, end_slope, x1, end_slope, s);
            let lift = cfg.step_height_m * (PI * s).sin().powi(2);
            Vec3::new(x, rest_ankle.y, rest_ankle.z + lift)
        }
    };

    let pelvis_rest = rig.links[pelvis_id.0].rest_world;

    for &t in &clip.times {
        let u = (t / duration).clamp(0.0, 1.0);
        let mut poses: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();

        // 1. Pelvis bounce (double frequency, lowest at mid-stance / double-support) + forward lean + hip sway
        let bounce = -cfg.bounce_m * (4.0 * PI * u).cos();
        let sway_y = 0.018 * (2.0 * PI * u).sin();
        let yaw_pelvis = 0.06 * (2.0 * PI * u).cos();
        let pitch_lean = cfg.lean_gain * speed.min(2.5);
        let q_pelvis_delta = Quat::from_axis_angle(Vec3::Z, yaw_pelvis)
            .mul(Quat::from_axis_angle(Vec3::Y, pitch_lean))
            .normalize();
        let pelvis_tf = Transform {
            pos: pelvis_rest.pos + Vec3::new(0.0, sway_y, bounce),
            rot: q_pelvis_delta.mul(pelvis_rest.rot).normalize(),
            scale: pelvis_rest.scale,
        };
        poses[pelvis_id.0] = pelvis_tf;
        let pelvis_delta_tf = pelvis_tf.compose(&pelvis_rest.inverse_rigid());

        // 2. Spine -> Chest -> Head follow pelvis with counter-yaw stabilization
        let q_counter_yaw = Quat::from_axis_angle(Vec3::Z, -0.7 * yaw_pelvis);
        for &sid in spine_ids.iter().chain(chest_ids.iter()).chain(head_ids.iter()) {
            let rest = rig.links[sid.0].rest_world;
            let base = pelvis_delta_tf.compose(&rest);
            poses[sid.0] = Transform {
                pos: base.pos,
                rot: q_counter_yaw.mul(base.rot).normalize(),
                scale: base.scale,
            };
        }

        // 3. Solve each 2-bone leg (`thigh`, `shin`) + `foot` with exact Analytic 2-Bone IK
        // Shift phase by +0.25 so u=0 / u=1 seam lies cleanly at mid-stance / mid-swing (zero discontinuity!).
        let leg_groups: [(&[LinkId], Option<LinkId>, f64); 2] = [
            (&leg_l, foot_l, 0.25),
            (&leg_r, foot_r, 0.75),
        ];
        for (leg_bones, foot_opt, phase_off) in leg_groups {
            if leg_bones.len() >= 2 {
                let thigh = leg_bones[0];
                let shin = leg_bones[1];
                let (h0_rest, h1_rest) = rest_segs[thigh.0];
                let (s0_rest, s1_rest) = rest_segs[shin.0];
                let l1 = (h1_rest - h0_rest).length();
                let l2 = (s1_rest - s0_rest).length();

                let hip_world = pelvis_delta_tf.transform_point(h0_rest);
                let ankle_target = foot_target(s1_rest, u + phase_off);
                let knee_pole = hip_world + Vec3::new(0.6, 0.0, -0.1);
                let ik = solve_two_bone_ik(hip_world, l1, l2, ankle_target, knee_pole);

                let thigh_rot = align_bone_rot(
                    rig.links[thigh.0].rest_world.rot,
                    (h1_rest - h0_rest).normalize_or_zero(),
                    (ik.mid - hip_world).normalize_or_zero(),
                );
                let shin_rot = align_bone_rot(
                    rig.links[shin.0].rest_world.rot,
                    (s1_rest - s0_rest).normalize_or_zero(),
                    (ik.end - ik.mid).normalize_or_zero(),
                );
                poses[thigh.0] = Transform::from_pos_rot(hip_world, thigh_rot);
                poses[shin.0] = Transform::from_pos_rot(ik.mid, shin_rot);

                if let Some(fid) = foot_opt {
                    let u_leg = (u + phase_off).rem_euclid(1.0);
                    // Flat during stance (0 deg pitch), C^1-smooth toe-off/heel-strike during swing
                    let foot_pitch = if u_leg < 0.5 {
                        0.0
                    } else {
                        let s = (u_leg - 0.5) / 0.5;
                        let env = (PI * s).sin().powi(2);
                        0.16 * env * (2.0 * PI * s).sin()
                    };
                    let f_rest = rig.links[fid.0].rest_world;
                    let f_rot = Quat::from_axis_angle(Vec3::Y, foot_pitch)
                        .mul(f_rest.rot)
                        .normalize();
                    poses[fid.0] = Transform::from_pos_rot(ik.end, f_rot);
                }
            }
        }

        // 4. Counter-swinging arms (opposite phase to ipsilateral legs)
        let chest_ref = chest_ids.first().copied().unwrap_or(pelvis_id);
        let chest_delta = poses[chest_ref.0].compose(&rig.links[chest_ref.0].rest_world.inverse_rigid());
        for (arm_bones, sign) in [(&arm_l, 1.0f64), (&arm_r, -1.0f64)] {
            let swing_ang = sign * cfg.arm_swing_rad * (2.0 * PI * u).sin();
            if let Some(&uarm) = arm_bones.first() {
                let (a0_rest, a1_rest) = rest_segs[uarm.0];
                let shoulder_w = chest_delta.transform_point(a0_rest);
                let q_swing = Quat::from_axis_angle(Vec3::Y, swing_ang);
                let u_rot = q_swing.mul(rig.links[uarm.0].rest_world.rot).normalize();
                poses[uarm.0] = Transform::from_pos_rot(shoulder_w, u_rot);

                if let Some(&farm) = arm_bones.get(1) {
                    let elbow_w = shoulder_w
                        + q_swing.rotate_vec3(a1_rest - a0_rest);
                    // Slight natural elbow bend forward (-Y rotation bends downward arm toward +X),
                    // using C^inf smooth-ReLU so elbow angular velocity has zero seam discontinuity.
                    let smooth_pos = 0.5 * (swing_ang + (swing_ang * swing_ang + 0.04).sqrt());
                    let elbow_bend = -0.25 - 0.15 * smooth_pos;
                    let f_rot = Quat::from_axis_angle(Vec3::Y, swing_ang + elbow_bend)
                        .mul(rig.links[farm.0].rest_world.rot)
                        .normalize();
                    poses[farm.0] = Transform::from_pos_rot(elbow_w, f_rot);
                }
            }
        }

        // 5. Base placement of tail bones before Rain World secondary spring pass
        for &tid in &tail_ids {
            let rest = rig.links[tid.0].rest_world;
            poses[tid.0] = pelvis_delta_tf.compose(&rest);
        }

        // Push frame with hemisphere alignment
        for (tr, tf) in tracks.iter_mut().zip(poses.iter()) {
            let rot = if let Some(&prev) = tr.rotations.last() {
                tf.rot.normalize().align_hemisphere(prev)
            } else {
                tf.rot.normalize()
            };
            tr.positions.push(tf.pos);
            tr.rotations.push(rot);
            tr.scales.push(tf.scale);
        }
    }

    clip.link_tracks = tracks;

    // 6. Rain World strict one-way cosmetic secondary chain pass on `tail` bones
    if !tail_ids.is_empty() && cfg.secondary_halflife > 1e-4 {
        apply_secondary_chain(rig, &mut clip, &tail_ids, cfg.secondary_halflife);
    }

    clip
}

/// Rain World strict one-way secondary spring lag down a chain of cosmetic bones (e.g. tail/ears/cape).
/// Uses Holden's exact SO(3) critically damped spring with a warm-up cycle on looped clips so seams stay C^1.
pub fn apply_secondary_chain(
    rig: &RigGraph,
    clip: &mut Clip,
    chain_bones: &[LinkId],
    halflife: f64,
) {
    let n = clip.num_frames();
    if n < 2 || chain_bones.is_empty() || halflife <= 1e-5 {
        return;
    }

    for (ci, &bid) in chain_bones.iter().enumerate() {
        // Find parent bone in rig
        let parent_id = rig
            .joints
            .iter()
            .find(|j| j.child == bid && !j.is_loop_closure)
            .map(|j| j.parent)
            .unwrap_or(rig.root);
        let p_rest = rig.links[parent_id.0].rest_world;
        let b_rest = rig.links[bid.0].rest_world;
        let rel_pos_local = p_rest.inverse_rigid().transform_point(b_rest.pos);
        let rel_rot_local = p_rest.rot.conjugate().mul(b_rest.rot).normalize();

        // Gather parent poses across all frames
        let parent_poses: Vec<Transform> = (0..n)
            .map(|fi| {
                clip.link_tracks
                    .iter()
                    .find(|tr| tr.link_id == parent_id)
                    .map(|tr| Transform {
                        pos: tr.positions[fi],
                        rot: tr.rotations[fi],
                        scale: tr.scales[fi],
                    })
                    .unwrap_or(p_rest)
            })
            .collect();

        // Slight progressively softer lag further down the tail
        let hl = halflife * (1.0 + 0.35 * (ci as f64));
        let target_rots: Vec<Quat> = parent_poses
            .iter()
            .map(|ptf| ptf.rot.mul(rel_rot_local).normalize())
            .collect();

        let mut q = target_rots[0];
        let mut w = Vec3::ZERO;
        if clip.looped {
            for fi in 1..n {
                let dt = (clip.times[fi] - clip.times[fi - 1]).max(1e-6);
                let (qn, wn) = spring_follow_quat(q, w, target_rots[fi], hl, dt);
                q = qn;
                w = wn;
            }
        }

        let mut solved_pos = Vec::with_capacity(n);
        let mut solved_rot = Vec::with_capacity(n);
        solved_pos.push(parent_poses[0].transform_point(rel_pos_local));
        solved_rot.push(q);
        for fi in 1..n {
            let dt = (clip.times[fi] - clip.times[fi - 1]).max(1e-6);
            let (qn, wn) = spring_follow_quat(q, w, target_rots[fi], hl, dt);
            q = qn;
            w = wn;
            solved_pos.push(parent_poses[fi].transform_point(rel_pos_local));
            solved_rot.push(q.align_hemisphere(solved_rot[fi - 1]));
        }
        if clip.looped && n >= 2 {
            solved_pos[n - 1] = solved_pos[0];
            solved_rot[n - 1] = solved_rot[0].align_hemisphere(solved_rot[n - 2]);
        }

        if let Some(tr) = clip.link_tracks.iter_mut().find(|tr| tr.link_id == bid) {
            tr.positions = solved_pos;
            tr.rotations = solved_rot;
        }
    }
}
