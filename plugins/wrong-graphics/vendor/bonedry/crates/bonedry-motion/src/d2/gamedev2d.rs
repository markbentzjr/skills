//! 2D Gamedev Action, Combat, Pose-Mirroring, Upper-Body Layering & Root-Motion Generators.

use crate::d2::locomotion::{generate_walk_cycle_2d, WalkCycle2DConfig};
use crate::d2::procedural::{init_link_tracks_2d, push_frame_poses_2d};
use bonedry_core::d2::angle_diff;
use bonedry_core::{
    AnimEvent, Clip2D, HitboxKind, HitboxWindow2D, LinkId, Rig2D, RootMotionMode, Rot2,
    SmearArc2D, Transform2D, Vec2,
};
use std::collections::{HashMap, HashSet, VecDeque};
use std::f64::consts::PI;

fn smoothstep5(s: f64) -> f64 {
    let x = s.clamp(0.0, 1.0);
    x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
}

fn eval_tree_world_2d(rig: &Rig2D, local_deltas: &HashMap<LinkId, (Vec2, f64)>) -> Vec<Transform2D> {
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_of: HashMap<LinkId, LinkId> = HashMap::new();
    let mut children_of: HashMap<LinkId, Vec<LinkId>> = HashMap::new();
    for jid in tree_joints {
        let j = &rig.joints[jid.0];
        parent_of.insert(j.child, j.parent);
        children_of.entry(j.parent).or_default().push(j.child);
    }

    let mut poses: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
    let mut q = VecDeque::new();
    let mut vis = vec![false; rig.links.len()];
    if !rig.links.is_empty() {
        q.push_back(rig.root);
        vis[rig.root.0] = true;
    }
    while let Some(lid) = q.pop_front() {
        let rest_w = rig.links[lid.0].rest_world;
        let (dp, da) = local_deltas.get(&lid).copied().unwrap_or((Vec2::ZERO, 0.0));
        let cur_w = if let Some(&pid) = parent_of.get(&lid) {
            let parent_rest = rig.links[pid.0].rest_world;
            let rest_local = parent_rest.inverse().compose(&rest_w);
            let mod_local = Transform2D {
                pos: rest_local.pos + dp,
                rot: rest_local.rot.mul(Rot2::from_angle(da)).normalize(),
                scale: rest_local.scale,
                shear: rest_local.shear,
            };
            poses[pid.0].compose(&mod_local)
        } else {
            Transform2D {
                pos: rest_w.pos + dp,
                rot: rest_w.rot.mul(Rot2::from_angle(da)).normalize(),
                scale: rest_w.scale,
                shear: rest_w.shear,
            }
        };
        poses[lid.0] = cur_w;
        if let Some(ch) = children_of.get(&lid) {
            for &c in ch {
                if !vis[c.0] {
                    vis[c.0] = true;
                    q.push_back(c);
                }
            }
        }
    }
    poses
}

/// Generate a seamless looping 2D breathing idle animation.
#[must_use]
pub fn generate_idle_breathe_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    amplitude: f64,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration.max(0.5), fps, true);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);
    let amp = amplitude.clamp(0.1, 3.0);

    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);
    let torso = rig.link_id("torso");
    let head = rig.link_id("head");
    let arm_l = rig.link_id("upper_arm_L");
    let arm_r = rig.link_id("upper_arm_R");

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let th = 2.0 * PI * u;
        let breath = th.sin();
        let mut d: HashMap<LinkId, (Vec2, f64)> = HashMap::new();
        d.insert(pelvis, (Vec2::new(0.0, 0.012 * amp * breath), 0.015 * amp * breath));
        if let Some(t) = torso {
            d.insert(t, (Vec2::new(0.0, 0.008 * amp * breath), 0.032 * amp * breath));
        }
        if let Some(h) = head {
            d.insert(h, (Vec2::ZERO, -0.045 * amp * breath));
        }
        if let Some(al) = arm_l {
            d.insert(al, (Vec2::ZERO, -0.06 * amp * breath));
        }
        if let Some(ar) = arm_r {
            d.insert(ar, (Vec2::ZERO, 0.07 * amp * breath));
        }
        let poses = eval_tree_world_2d(rig, &d);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Generate a high-energy 2D run cycle with forward torso lean and automatic footstep events.
#[must_use]
pub fn generate_run_cycle_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    speed: f64,
    stride: f64,
) -> Clip2D {
    let mut clip = generate_walk_cycle_2d(
        rig,
        name,
        duration.max(0.45),
        fps,
        true,
        &WalkCycle2DConfig {
            speed_mps: speed.max(2.0),
            stride_m: stride.max(0.85),
            step_height_m: 0.16,
            bounce_m: 0.06,
            arm_swing_rad: 0.85,
            forward_lean_rad: -0.22,
            ..WalkCycle2DConfig::default()
        },
    );
    clip.events.push(AnimEvent {
        time: clip.duration * 0.25,
        name: "footstep_L".into(),
        value: Some("run".into()),
    });
    clip.events.push(AnimEvent {
        time: clip.duration * 0.75,
        name: "footstep_R".into(),
        value: Some("run".into()),
    });
    clip
}

/// Generate a 4-beat 2D melee swing attack (anticipation -> active strike -> hitstop -> recovery)
/// with automatic gameplay events, active hitbox window, and swoop smear ribbon.
#[must_use]
pub fn generate_swing_attack_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    arm: &str,
    damage: f64,
    reach_radius: f64,
) -> Clip2D {
    let dur = duration.max(0.35);
    let mut clip = Clip2D::new(name, dur, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    let is_left = arm.eq_ignore_ascii_case("left") || arm.eq_ignore_ascii_case("l");
    let strike_uarm = rig.link_id(if is_left { "upper_arm_L" } else { "upper_arm_R" });
    let strike_farm = rig.link_id(if is_left { "forearm_L" } else { "forearm_R" });
    let off_uarm = rig.link_id(if is_left { "upper_arm_R" } else { "upper_arm_L" });
    let torso = rig.link_id("torso");
    let head = rig.link_id("head");
    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);

    let t_wind = 0.28;
    let t_strike = 0.46;
    let t_hitstop = 0.56;

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let (swing, lunge) = if u < t_wind {
            let k = smoothstep5(u / t_wind);
            (-k, -0.35 * k)
        } else if u < t_strike {
            let k = smoothstep5((u - t_wind) / (t_strike - t_wind));
            (-1.0 + 2.15 * k, -0.35 + 1.35 * k)
        } else if u < t_hitstop {
            let k = smoothstep5((u - t_strike) / (t_hitstop - t_strike));
            (1.15 + 0.04 * k, 1.0 - 0.05 * k)
        } else {
            let k = smoothstep5((u - t_hitstop) / (1.0 - t_hitstop));
            (1.19 * (1.0 - k), 0.95 * (1.0 - k))
        };

        let mut d: HashMap<LinkId, (Vec2, f64)> = HashMap::new();
        let lunge_mag = (lunge * lunge + 0.02).sqrt() - (0.02_f64).sqrt();
        d.insert(pelvis, (Vec2::new(0.08 * lunge, -0.03 * lunge_mag), -0.06 * lunge));
        if let Some(t) = torso {
            d.insert(t, (Vec2::ZERO, -0.24 * lunge + 0.12 * swing.min(0.0)));
        }
        if let Some(h) = head {
            d.insert(h, (Vec2::ZERO, 0.16 * lunge));
        }
        if let Some(ua) = strike_uarm {
            // In 2D Y-up, arm hangs down (-pi/2); windup lifts high (+CCW ~ +2.1 rad), strike whips forward/down!
            let ang = if swing < 0.0 {
                -2.0 * swing // windup raises arm high overhead/back
            } else {
                (2.0 - 1.55 * swing).max(-0.4) // whip downward across front arc
            };
            d.insert(ua, (Vec2::ZERO, ang));
        }
        if let Some(fa) = strike_farm {
            let elbow = if swing < 0.0 { 0.85 * (-swing) } else { 0.15 * (1.0 - swing.min(1.0)) };
            d.insert(fa, (Vec2::ZERO, elbow));
        }
        if let Some(oa) = off_uarm {
            d.insert(oa, (Vec2::ZERO, -0.55 * swing));
        }
        let poses = eval_tree_world_2d(rig, &d);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    crate::polish::apply_foot_lock_2d(rig, &mut clip, 0.12);
    clip.events.push(AnimEvent {
        time: dur * t_wind,
        name: "sfx_swing".into(),
        value: Some(arm.to_string()),
    });
    clip.events.push(AnimEvent {
        time: dur * t_strike,
        name: "vfx_slash".into(),
        value: Some("impact".into()),
    });
    clip.events.push(AnimEvent {
        time: dur * 0.72,
        name: "cancel_window".into(),
        value: None,
    });
    if let Some(fa) = strike_farm {
        let (hb_off, hb_rad, sm_base, sm_tip) = if let Some(prop) =
            rig.equipped_props.iter().find(|p| p.parent == fa)
        {
            let p_tf = Transform2D::from_pos_angle(prop.local_offset, prop.local_angle);
            let b = p_tf.transform_point(prop.base_local);
            let tip = p_tf.transform_point(prop.tip_local);
            let mid = (b + tip) * 0.5;
            let rad = ((tip - b).length() * 0.30).max(reach_radius).max(0.14);
            (mid, rad, b, tip)
        } else {
            let len = rig.links[fa.0].bone_length.unwrap_or(0.24);
            (
                Vec2::new(len * 1.45, 0.0),
                reach_radius.max(0.10),
                Vec2::new(len * 0.45, 0.0),
                Vec2::new(len * 2.15, 0.0),
            )
        };
        clip.hitboxes.push(HitboxWindow2D {
            name: "weapon_slash".into(),
            bone: fa,
            start_time: dur * t_wind,
            end_time: dur * t_hitstop,
            local_offset: hb_off,
            radius: hb_rad,
            damage: damage.max(1.0),
            kind: HitboxKind::Hitbox,
        });
        clip.smear_arcs.push(SmearArc2D {
            name: "slash_smear".into(),
            bone: fa,
            start_time: dur * t_wind,
            end_time: dur * t_strike,
            base_local: sm_base,
            tip_local: sm_tip,
            color: [1.0, 0.76, 0.24, 0.58],
        });
    }
    clip
}

/// Generate a 2D directional hit-reaction stagger with damped recovery and i-frame window.
#[must_use]
pub fn generate_hit_react_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    dir_x: f64,
    strength: f64,
) -> Clip2D {
    let dur = duration.max(0.30);
    let mut clip = Clip2D::new(name, dur, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);
    let sgn = if dir_x >= 0.0 { 1.0 } else { -1.0 };
    let str_c = strength.clamp(0.1, 2.5);

    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);
    let torso = rig.link_id("torso");
    let head = rig.link_id("head");
    let arm_l = rig.link_id("upper_arm_L");
    let arm_r = rig.link_id("upper_arm_R");

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let env = if u < 0.22 {
            smoothstep5(u / 0.22)
        } else {
            let r = (u - 0.22) / 0.78;
            (1.0 - smoothstep5(r)) * (1.0 + 0.12 * (r * 2.0 * PI).sin())
        };
        let mag = env * str_c;
        let mut d: HashMap<LinkId, (Vec2, f64)> = HashMap::new();
        d.insert(pelvis, (Vec2::new(sgn * 0.14 * mag, -0.04 * mag), -sgn * 0.14 * mag));
        if let Some(t) = torso {
            d.insert(t, (Vec2::ZERO, -sgn * 0.32 * mag));
        }
        if let Some(h) = head {
            d.insert(h, (Vec2::ZERO, -sgn * 0.42 * mag));
        }
        if let Some(al) = arm_l {
            d.insert(al, (Vec2::ZERO, sgn * 0.65 * mag));
        }
        if let Some(ar) = arm_r {
            d.insert(ar, (Vec2::ZERO, sgn * 0.50 * mag));
        }
        let poses = eval_tree_world_2d(rig, &d);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    crate::polish::apply_foot_lock_2d(rig, &mut clip, 0.12);
    clip.events.push(AnimEvent {
        time: 0.0,
        name: "sfx_hit".into(),
        value: None,
    });
    clip.hitboxes.push(HitboxWindow2D {
        name: "hit_iframes".into(),
        bone: pelvis,
        start_time: 0.0,
        end_time: dur * 0.55,
        local_offset: Vec2::ZERO,
        radius: 0.25,
        damage: 0.0,
        kind: HitboxKind::IFrame,
    });
    clip
}

/// Mirror a 2D clip across the Y axis (`+X` <-> `-X`) and swap `*_L` <-> `*_R` tracks.
#[must_use]
pub fn mirror_clip_2d(rig: &Rig2D, clip: &Clip2D, name: impl Into<String>) -> Clip2D {
    let mut out = clip.clone();
    out.name = name.into();
    let src_by_id: HashMap<LinkId, usize> = clip
        .link_tracks
        .iter()
        .enumerate()
        .map(|(i, t)| (t.link_id, i))
        .collect();

    for tr in &mut out.link_tracks {
        let partner = if let Some(stem) = tr.link_name.strip_suffix("_L") {
            format!("{stem}_R")
        } else if let Some(stem) = tr.link_name.strip_suffix("_R") {
            format!("{stem}_L")
        } else {
            tr.link_name.clone()
        };
        let src_id = rig.link_id(&partner).unwrap_or(tr.link_id);
        if let Some(&si) = src_by_id.get(&src_id) {
            let src = &clip.link_tracks[si];
            tr.positions = src.positions.iter().map(|&p| Vec2::new(-p.x, p.y)).collect();
            tr.angles = src.angles.iter().map(|&a| PI - a).collect();
            tr.scales = src.scales.clone();
            tr.shears = src.shears.iter().map(|&s| Vec2::new(-s.x, s.y)).collect();
        }
    }
    out
}

/// Layer a 2D `overlay` clip (e.g. attack/aim) onto a `base` clip (e.g. run) on `mask_links`.
#[must_use]
pub fn apply_additive_layer_2d(
    rig: &Rig2D,
    base: &Clip2D,
    overlay: &Clip2D,
    mask_links: &[LinkId],
    weight: f64,
    name: impl Into<String>,
) -> Clip2D {
    let w = weight.clamp(0.0, 1.0);
    let mask: HashSet<LinkId> = mask_links.iter().copied().collect();
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_of: HashMap<LinkId, LinkId> = HashMap::new();
    let mut children_of: HashMap<LinkId, Vec<LinkId>> = HashMap::new();
    for jid in tree_joints {
        let j = &rig.joints[jid.0];
        parent_of.insert(j.child, j.parent);
        children_of.entry(j.parent).or_default().push(j.child);
    }

    let mut out = base.clone();
    out.name = name.into();
    let n = out.num_frames();
    let mut new_tracks = init_link_tracks_2d(rig, n);

    for fi in 0..n {
        let t = out.times[fi];
        let u = if out.duration > 1e-9 { t / out.duration } else { 0.0 };
        let t_ov = u * overlay.duration;
        let base_poses = base.sample_all_links(rig, t);
        let ov_poses = overlay.sample_all_links(rig, t_ov);

        let mut blended = base_poses.clone();
        let mut q = VecDeque::new();
        let mut vis = vec![false; rig.links.len()];
        if !rig.links.is_empty() {
            q.push_back(rig.root);
            vis[rig.root.0] = true;
        }
        while let Some(lid) = q.pop_front() {
            if mask.contains(&lid) {
                if let Some(&pid) = parent_of.get(&lid) {
                    let b_loc = base_poses[pid.0].inverse().compose(&base_poses[lid.0]);
                    let o_loc = ov_poses[pid.0].inverse().compose(&ov_poses[lid.0]);
                    let b_ang = b_loc.rot.angle();
                    let da = angle_diff(b_ang, o_loc.rot.angle());
                    let loc = Transform2D {
                        pos: b_loc.pos.lerp(o_loc.pos, w),
                        rot: Rot2::from_angle(b_ang + da * w),
                        scale: b_loc.scale.lerp(o_loc.scale, w),
                        shear: b_loc.shear.lerp(o_loc.shear, w),
                    };
                    blended[lid.0] = blended[pid.0].compose(&loc);
                } else {
                    let b_ang = base_poses[lid.0].rot.angle();
                    let da = angle_diff(b_ang, ov_poses[lid.0].rot.angle());
                    blended[lid.0] = Transform2D {
                        pos: base_poses[lid.0].pos.lerp(ov_poses[lid.0].pos, w),
                        rot: Rot2::from_angle(b_ang + da * w),
                        scale: base_poses[lid.0].scale.lerp(ov_poses[lid.0].scale, w),
                        shear: base_poses[lid.0].shear.lerp(ov_poses[lid.0].shear, w),
                    };
                }
            }
            if let Some(ch) = children_of.get(&lid) {
                for &c in ch {
                    if !vis[c.0] {
                        vis[c.0] = true;
                        q.push_back(c);
                    }
                }
            }
        }
        push_frame_poses_2d(&mut new_tracks, &blended);
    }

    out.link_tracks = new_tracks;
    out.events.extend(overlay.events.iter().cloned());
    out.hitboxes.extend(overlay.hitboxes.iter().cloned());
    out.smear_arcs.extend(overlay.smear_arcs.iter().cloned());
    out.slot_swaps.extend(overlay.slot_swaps.iter().cloned());
    out
}

/// Apply 2D root-motion extraction (`Extract` bakes `+X` travel; `InPlace` locks X drift).
pub fn apply_root_motion_2d(rig: &Rig2D, clip: &mut Clip2D, mode: RootMotionMode) {
    clip.root_motion_mode = mode;
    let n = clip.num_frames();
    if n == 0 || clip.link_tracks.is_empty() {
        return;
    }
    match mode {
        RootMotionMode::None => {}
        RootMotionMode::Extract => {
            let speed = clip.declared_speed_mps.unwrap_or(0.0);
            if speed.abs() > 1e-6 {
                for tr in &mut clip.link_tracks {
                    for (fi, pos) in tr.positions.iter_mut().enumerate() {
                        pos.x += speed * clip.times[fi];
                    }
                }
                for ct in &mut clip.cloth_tracks {
                    for (fi, frame) in ct.frames.iter_mut().enumerate() {
                        let dx = speed * clip.times[fi];
                        for p in frame {
                            p.x += dx;
                        }
                    }
                }
                clip.looped = false;
            }
        }
        RootMotionMode::InPlace => {
            let Some(root_tr) = clip.link_tracks.iter().find(|t| t.link_id == rig.root) else {
                return;
            };
            let x0 = root_tr.positions[0].x;
            let dx_list: Vec<f64> = root_tr.positions.iter().map(|p| p.x - x0).collect();
            for tr in &mut clip.link_tracks {
                for (fi, pos) in tr.positions.iter_mut().enumerate() {
                    pos.x -= dx_list[fi];
                }
            }
            for ct in &mut clip.cloth_tracks {
                for (fi, frame) in ct.frames.iter_mut().enumerate() {
                    let dx = dx_list[fi];
                    for p in frame {
                        p.x -= dx;
                    }
                }
            }
        }
    }
}

/// Apply 2D weighted torso/head Look-At rotation toward `target_world` across every frame.
pub fn apply_look_at_2d(rig: &Rig2D, clip: &mut Clip2D, target_world: Vec2, weight: f64) {
    let w = weight.clamp(0.0, 1.0);
    if w < 1e-4 || clip.times.is_empty() {
        return;
    }
    let Some(head_id) = rig.link_id("head") else { return };
    let Some(hi) = clip.link_tracks.iter().position(|t| t.link_id == head_id) else { return };
    let n = clip.num_frames();
    for fi in 0..n {
        let pos = clip.link_tracks[hi].positions[fi];
        let to_t = target_world - pos;
        if to_t.length_sq() < 1e-6 {
            continue;
        }
        // Head bone points +Y at rest (angle = +PI/2); facing right (+X) corresponds to angle = PI/2
        let aim_ang = to_t.y.atan2(to_t.x);
        let delta = aim_ang.clamp(-0.75, 0.75) * w;
        clip.link_tracks[hi].angles[fi] += delta;
    }
}

/// Lock the off-hand 2D 2-bone arm (`upper_arm_L`/`forearm_L` or `_R`) onto an equipped 2D weapon's
/// `offhand_grip_local` via analytic 2D 2-bone IK on every frame.
pub fn apply_two_hand_grip_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    prop_name: Option<&str>,
    offhand_arm: &str,
) {
    let prop = match prop_name {
        Some(nm) => rig.equipped_props.iter().find(|p| p.name == nm),
        None => rig.equipped_props.iter().find(|p| p.offhand_grip_local.is_some()),
    };
    let Some(prop) = prop else { return };
    let Some(grip_local) = prop.offhand_grip_local else { return };

    let is_right = offhand_arm.eq_ignore_ascii_case("right") || offhand_arm.eq_ignore_ascii_case("r");
    let Some(ua_id) = rig.link_id(if is_right { "upper_arm_R" } else { "upper_arm_L" }) else {
        return;
    };
    let Some(fa_id) = rig.link_id(if is_right { "forearm_R" } else { "forearm_L" }) else {
        return;
    };
    let Some(ua_ti) = clip.link_tracks.iter().position(|t| t.link_id == ua_id) else { return };
    let Some(fa_ti) = clip.link_tracks.iter().position(|t| t.link_id == fa_id) else { return };
    let Some(wp_ti) = clip.link_tracks.iter().position(|t| t.link_id == prop.parent) else { return };

    let l1 = rig.links[ua_id.0].bone_length.unwrap_or(0.28).max(0.10);
    let l2 = rig.links[fa_id.0].bone_length.unwrap_or(0.24).max(0.10);
    let prop_tf = Transform2D::from_pos_angle(prop.local_offset, prop.local_angle);
    let n = clip.num_frames();
    for fi in 0..n {
        let wp_tf = Transform2D::from_pos_angle(
            clip.link_tracks[wp_ti].positions[fi],
            clip.link_tracks[wp_ti].angles[fi],
        );
        let target = wp_tf.compose(&prop_tf).transform_point(grip_local);
        let shoulder = clip.link_tracks[ua_ti].positions[fi];
        let d_vec = target - shoulder;
        let dist = d_vec.length().clamp((l1 - l2).abs() + 1e-3, (l1 + l2) * 0.995);
        let base_ang = d_vec.y.atan2(d_vec.x);
        let cos_a = ((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)).clamp(-1.0, 1.0);
        let a = cos_a.acos();
        let u_ang = base_ang - a; // natural downward elbow bend in side-view
        let elbow = shoulder + Vec2::from_angle(u_ang) * l1;
        let f_ang = (target - elbow).y.atan2((target - elbow).x);
        clip.link_tracks[ua_ti].angles[fi] = u_ang;
        clip.link_tracks[fa_ti].positions[fi] = elbow;
        clip.link_tracks[fa_ti].angles[fi] = f_ang;
    }
}
