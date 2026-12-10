//! 2D Procedural Locomotion & Botanical Sway:
//! - `generate_walk_cycle_2d`: Stride-wheel zero-foot-slide 2D walk/run for bipeds & quadrupeds
//! - `generate_jump_cycle_2d`: Anticipation crouch -> launch stretch -> apex -> landing squash
//! - `generate_wind_sway_2d`: Multi-harmonic 2D cantilever foliage/banner sway

use crate::d2::procedural::{apply_secondary_chain_2d, init_link_tracks_2d, push_frame_poses_2d};
use bonedry_core::d2::angle_diff;
use bonedry_core::{Clip2D, LinkId, Rig2D, Rot2, Transform2D, Vec2};
use bonedry_solve::{solve_two_bone_ik_2d, TwoBone2DConfig};
use std::f64::consts::PI;

/// Parameters for [`generate_walk_cycle_2d`].
#[derive(Debug, Clone)]
pub struct WalkCycle2DConfig {
    pub stride_m: f64,
    pub speed_mps: f64,
    pub step_height_m: f64,
    pub bounce_m: f64,
    pub forward_lean_rad: f64,
    pub arm_swing_rad: f64,
    pub softness: f64,
}

impl Default for WalkCycle2DConfig {
    fn default() -> Self {
        Self {
            stride_m: 0.72,
            speed_mps: 1.4,
            step_height_m: 0.11,
            bounce_m: 0.032,
            forward_lean_rad: 0.08,
            arm_swing_rad: 0.45,
            softness: 0.02,
        }
    }
}

/// Generate a stride-synced, zero-foot-slide 2D walk/run cycle driven by semantic bone tags
/// (`pelvis`, `spine`, `head`, `leg_L/R`, `shin_L/R`, `foot_L/R`, `arm_L/R`, `forearm_L/R`, `cape`/`tail`).
#[must_use]
pub fn generate_walk_cycle_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    cfg: &WalkCycle2DConfig,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, looped);
    clip.declared_speed_mps = Some(cfg.speed_mps);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    let pelvis_id = rig
        .links_with_tag("pelvis")
        .first()
        .copied()
        .unwrap_or(rig.root);
    let pelvis_rest = rig.links[pelvis_id.0].rest_world;
    let ground_y = rig.ground_y.unwrap_or(0.0);

    // Discover left/right legs and arms by semantic tags or conventional names
    let find_link = |tag: &str, fallback: &str| -> Option<LinkId> {
        rig.links_with_tag(tag)
            .first()
            .copied()
            .or_else(|| rig.link_id(fallback))
    };

    let legs: Vec<(LinkId, LinkId, Option<LinkId>, f64, i8)> = [
        ("leg_L", "thigh_L", "shin_L", "shin_L", "foot_L", 0.25, 1i8),
        ("leg_R", "thigh_R", "shin_R", "shin_R", "foot_R", 0.75, 1i8),
    ]
    .iter()
    .filter_map(|&(ut, un, lt, ln, ft, phase, bend)| {
        let u = find_link(ut, un)?;
        let l = find_link(lt, ln).or_else(|| {
            rig.joints
                .iter()
                .find(|j| j.parent == u && !j.is_loop_closure)
                .map(|j| j.child)
        })?;
        let f = find_link(ft, ft);
        Some((u, l, f, phase, bend))
    })
    .collect();

    let arms: Vec<(LinkId, Option<LinkId>, f64)> = [
        ("arm_L", "upper_arm_L", "forearm_L", 0.5),
        ("arm_R", "upper_arm_R", "forearm_R", 0.0),
    ]
    .iter()
    .filter_map(|&(ut, un, ln, phase)| {
        let u = find_link(ut, un)?;
        let l = find_link(ln, ln).or_else(|| {
            rig.joints
                .iter()
                .find(|j| j.parent == u && !j.is_loop_closure)
                .map(|j| j.child)
        });
        Some((u, l, phase))
    })
    .collect();

    let spine_ids = rig.links_with_tag("spine");
    let head_ids = rig.links_with_tag("head");

    let half_stride = 0.5 * cfg.stride_m;
    let foot_rest_y = legs
        .first()
        .map(|&(_, l, _, _, _)| rig.bone_segment_world(l).1.y)
        .unwrap_or(ground_y + 0.05);

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let theta = 2.0 * PI * u;

        let mut poses: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();

        // 1. Pelvis vertical double-frequency bob + slight forward pitch lean
        let bob = -cfg.bounce_m * (2.0 * theta).cos();
        let pelvis_shift = Vec2::new(0.0, bob);
        let pelvis_rot_delta = -cfg.forward_lean_rad + 0.03 * (2.0 * theta).sin();
        poses[pelvis_id.0] = Transform2D {
            pos: pelvis_rest.pos + pelvis_shift,
            rot: pelvis_rest.rot.mul(Rot2::from_angle(pelvis_rot_delta)).normalize(),
            scale: pelvis_rest.scale,
            shear: Vec2::ZERO,
        };

        // 2. Spine & Head follow pelvis
        for &sid in &spine_ids {
            let rel_pos = rig.links[sid.0].rest_world.pos - pelvis_rest.pos;
            let world_p = poses[pelvis_id.0].pos + Rot2::from_angle(pelvis_rot_delta).rotate(rel_pos);
            let rot = rig.links[sid.0]
                .rest_world
                .rot
                .mul(Rot2::from_angle(pelvis_rot_delta * 0.8))
                .normalize();
            poses[sid.0] = Transform2D::from_pos_rot(world_p, rot);
        }
        for &hid in &head_ids {
            let rel_pos = rig.links[hid.0].rest_world.pos - pelvis_rest.pos;
            let world_p = poses[pelvis_id.0].pos + Rot2::from_angle(pelvis_rot_delta).rotate(rel_pos);
            // Head stays level (counter-rotates lean)
            poses[hid.0] = Transform2D::from_pos_rot(world_p, rig.links[hid.0].rest_world.rot);
        }

        // 3. Stride-wheel legs solved via Analytic 2D Soft 2-Bone IK
        for &(thigh, shin, foot_opt, phase_off, bend_dir) in &legs {
            let hip_rel = rig.links[thigh.0].rest_world.pos - pelvis_rest.pos;
            let hip_w = poses[pelvis_id.0].pos + Rot2::from_angle(pelvis_rot_delta).rotate(hip_rel);
            let l1 = rig.links[thigh.0].bone_length.unwrap_or(0.4);
            let l2 = rig.links[shin.0].bone_length.unwrap_or(0.38);

            let p = (u + phase_off).rem_euclid(1.0);
            // Stance [0.0, 0.5]: constant-speed ground contact (zero foot slide in world frame)
            // Swing  [0.5, 1.0]: exact C2 quintic matching pos, vel (-2H), and zero accel at both ends
            let (fx, fy, foot_pitch) = if p < 0.5 {
                let s = p * 2.0; // 0 -> 1
                let x = half_stride * (1.0 - 2.0 * s);
                (x, foot_rest_y, 0.0)
            } else {
                let s = (p - 0.5) * 2.0; // 0 -> 1
                let q = s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
                let x = -half_stride - 2.0 * half_stride * s + 4.0 * half_stride * q;
                let sin_s = (PI * s).sin();
                let s3 = sin_s * sin_s * sin_s;
                let lift = cfg.step_height_m * s3;
                let pitch = 0.18 * s3 * (PI * s).cos();
                (x, foot_rest_y + lift, pitch)
            };

            let foot_target = Vec2::new(hip_rel.x + fx, fy);
            let sol = solve_two_bone_ik_2d(
                hip_w,
                l1,
                l2,
                foot_target,
                &TwoBone2DConfig {
                    bend_dir,
                    softness: cfg.softness,
                    stretch: false,
                    max_stretch: 1.0,
                },
            );
            poses[thigh.0] = Transform2D::from_pos_rot(hip_w, Rot2::from_angle(sol.angle1));
            poses[shin.0] = Transform2D::from_pos_rot(sol.mid, Rot2::from_angle(sol.angle2));
            if let Some(foot_id) = foot_opt {
                let rest_f_ang = rig.links[foot_id.0].rest_world.rot.angle();
                poses[foot_id.0] =
                    Transform2D::from_pos_rot(sol.end, Rot2::from_angle(rest_f_ang + foot_pitch));
            }
        }

        // 4. Counter-swinging arms
        let shoulder_parent = spine_ids.first().copied().unwrap_or(pelvis_id);
        let sp_rest = rig.links[shoulder_parent.0].rest_world;
        let sp_cur = poses[shoulder_parent.0];
        let sp_drot = angle_diff(sp_rest.rot.angle(), sp_cur.rot.angle());
        for &(upper, lower_opt, phase_off) in &arms {
            let p = (u + phase_off).rem_euclid(1.0);
            let swing = cfg.arm_swing_rad * (2.0 * PI * p).sin();
            let sh_rel = rig.links[upper.0].rest_world.pos - sp_rest.pos;
            let sh_w = sp_cur.pos + Rot2::from_angle(sp_drot).rotate(sh_rel);
            let u_ang = rig.links[upper.0].rest_world.rot.angle() + swing;
            let u_len = rig.links[upper.0].bone_length.unwrap_or(0.30);
            poses[upper.0] = Transform2D::from_pos_rot(sh_w, Rot2::from_angle(u_ang));
            if let Some(lower) = lower_opt {
                let elbow_w = sh_w + Rot2::from_angle(u_ang).rotate(Vec2::new(u_len, 0.0));
                let bend = 0.25 + 0.28 * (0.5 + 0.5 * (2.0 * PI * p).sin());
                let l_ang = u_ang + bend;
                poses[lower.0] = Transform2D::from_pos_rot(elbow_w, Rot2::from_angle(l_ang));
            }
        }

        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;

    // 5. Automatically drive secondary cape or tail chains if present on the rig!
    let mut secondary = rig.links_with_tag("cape");
    secondary.extend(rig.links_with_tag("tail"));
    if !secondary.is_empty() {
        apply_secondary_chain_2d(
            rig,
            &mut clip,
            &secondary,
            0.08,
            rig.gravity,
            Vec2::new(-cfg.speed_mps * 0.6, 0.0),
        );
    }

    clip
}

/// Generate a 2D jump cycle (anticipation crouch -> launch stretch -> airborne tuck -> landing squash).
#[must_use]
pub fn generate_jump_cycle_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    jump_height_m: f64,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);
    let pelvis_id = rig.links_with_tag("pelvis").first().copied().unwrap_or(rig.root);
    let pelvis_rest = rig.links[pelvis_id.0].rest_world;

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let (dy, sx, sy) = if u < 0.20 {
            // Anticipation crouch
            let s = (u / 0.20 * PI).sin();
            (-0.14 * s, 1.0 + 0.14 * s, 1.0 / (1.0 + 0.14 * s))
        } else if u < 0.80 {
            // Parabolic flight arc
            let s = (u - 0.20) / 0.60;
            let arc = 4.0 * s * (1.0 - s);
            let stretch = (1.0 - (2.0 * s - 1.0).abs()).max(0.0);
            let sy_f = 1.0 + 0.15 * (1.0 - stretch);
            (jump_height_m * arc, 1.0 / sy_f, sy_f)
        } else {
            // Landing squash & recovery
            let s = ((u - 0.80) / 0.20 * PI).sin();
            (-0.12 * s, 1.0 + 0.16 * s, 1.0 / (1.0 + 0.16 * s))
        };

        let poses: Vec<Transform2D> = rig
            .links
            .iter()
            .map(|l| {
                let mut tf = l.rest_world;
                tf.pos.y += dy;
                if l.id == pelvis_id || l.tags.iter().any(|t| t == "spine") {
                    tf.scale = Vec2::new(tf.scale.x * sx, tf.scale.y * sy);
                }
                tf
            })
            .collect();
        let _ = pelvis_rest;
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Generate periodic multi-harmonic 2D cantilever wind sway for plants, trees, banners, or hair.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn generate_wind_sway_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    wind_speed: f64,
    gust_hz: f64,
    stiffness: f64,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    // Compute topological depth from root so tips sway more than trunk base
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut depth = vec![0usize; rig.links.len()];
    for _ in 0..rig.links.len() {
        for &jid in &tree_joints {
            let j = &rig.joints[jid.0];
            depth[j.child.0] = depth[j.child.0].max(depth[j.parent.0] + 1);
        }
    }

    let base_freq = if looped {
        (gust_hz * duration).round().max(1.0) / duration
    } else {
        gust_hz.max(0.1)
    };
    let amp_base = (0.04 * wind_speed / stiffness.max(0.1)).clamp(0.01, 0.55);

    for fi in 0..n {
        let t = clip.times[fi];
        let mut q_map = std::collections::HashMap::new();
        for &jid in &tree_joints {
            let j = &rig.joints[jid.0];
            let d = (depth[j.child.0] as f64).max(1.0);
            let phase = d * 0.7 + (j.id.0 as f64) * 0.45;
            let w1 = (2.0 * PI * base_freq * t - phase).sin();
            let w2 = 0.35 * (4.0 * PI * base_freq * t - 1.4 * phase).sin();
            let sway = -amp_base * (0.45 + 0.35 * d) * (0.3 + w1 + w2);
            q_map.insert(jid, sway);
        }
        let poses = bonedry_solve::evaluate_fk_2d(rig, None, &q_map);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}
