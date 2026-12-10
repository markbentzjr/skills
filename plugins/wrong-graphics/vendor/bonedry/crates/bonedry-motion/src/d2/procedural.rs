//! 2D Procedural Motion & Physics Rollouts:
//! - `generate_simulate_2d`: Full forward-dynamics `SE(2)` XPBD simulation
//! - `generate_actuate_2d`: Keyed motor actuation with closed-loop XPBD
//! - `generate_ik_track_2d`: 2-Bone Soft/Stretchy IK, Planar FABRIK, and SDLS IK path tracking
//! - `apply_squash_stretch_2d`: Area-preserving (`sx * sy = 1`) velocity/accel squash & stretch
//! - `apply_secondary_chain_2d`: 2D angular spring / Verlet follow-through (capes, hair, tails)
//! - `apply_keyframe_2d`: Explicit pose & draw-order keyframing

use crate::d2::spring::spring_follow_angle;
use crate::procedural::EaseMode;
use bonedry_core::d2::angle_diff;
use bonedry_core::{
    Clip2D, DrawOrderEvent2D, IkSolver2DKind, JointId, JointKind2D, JointTrack2D, LinkId,
    LinkTrack2D, Rig2D, Rot2, Transform2D, Vec2,
};
use bonedry_solve::{
    active_chain_dofs_2d, apply_path_constraint_2d, apply_transform_constraints_2d,
    evaluate_fk_2d, solve_fabrik_2d, solve_sdls_ik_2d, solve_two_bone_ik_2d, EffectorTarget2D,
    Fabrik2DConfig, JointDrive2D, Sdls2DConfig, TwoBone2DConfig, XpbdConfig2D, XpbdSolver2D,
};
use std::collections::HashMap;

/// Motor actuation target for a 2D joint.
#[derive(Debug, Clone)]
pub struct ActuateTarget2D {
    pub joint_id: JointId,
    pub from: f64,
    pub to: f64,
    pub ease: EaseMode,
    pub cyclic: bool,
    pub continuous: bool,
}

/// 2D IK path tracking specification.
#[derive(Debug, Clone)]
pub struct IkTrack2DSpec {
    pub link: LinkId,
    pub tip_local: Vec2,
    pub path: Vec<Vec2>,
    pub solver: IkSolver2DKind,
    pub bend_dir: i8,
    pub softness: f64,
    pub stretch: bool,
    pub max_stretch: f64,
    pub posture_weight: f64,
}

/// Optional explicit keyframe override for a single link at time `time`.
#[derive(Debug, Clone)]
pub struct Keyframe2DSpec {
    pub time: f64,
    pub link: LinkId,
    pub pos: Option<Vec2>,
    pub angle: Option<f64>,
    pub scale: Option<Vec2>,
    pub shear: Option<Vec2>,
    pub ease: EaseMode,
}

pub(crate) fn init_link_tracks_2d(rig: &Rig2D, num_frames: usize) -> Vec<LinkTrack2D> {
    rig.links
        .iter()
        .map(|l| LinkTrack2D {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(num_frames),
            angles: Vec::with_capacity(num_frames),
            scales: Vec::with_capacity(num_frames),
            shears: Vec::with_capacity(num_frames),
        })
        .collect()
}

pub(crate) fn push_frame_poses_2d(tracks: &mut [LinkTrack2D], poses: &[Transform2D]) {
    for (tr, tf) in tracks.iter_mut().zip(poses.iter()) {
        let raw_a = tf.rot.angle();
        let unwrapped = if let Some(&prev) = tr.angles.last() {
            prev + angle_diff(prev, raw_a)
        } else {
            raw_a
        };
        tr.positions.push(tf.pos);
        tr.angles.push(unwrapped);
        tr.scales.push(tf.scale);
        tr.shears.push(tf.shear);
    }
}

/// Full forward-dynamics 2D XPBD physics rollout (gravity, contacts, friction, restitution,
/// wheel motors, springs, ragdolls, closed loops).
#[must_use]
pub fn generate_simulate_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    mut cfg: XpbdConfig2D,
    initial_vels: &HashMap<LinkId, (Vec2, f64)>,
    motor_drives: &HashMap<JointId, JointDrive2D>,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, false);
    clip.is_physics_sim = true;
    let n = clip.num_frames();
    let dt = duration / ((n - 1).max(1) as f64);

    if cfg.gravity == Vec2::ZERO && rig.gravity != Vec2::ZERO {
        cfg.gravity = rig.gravity;
    }
    let mut solver = XpbdSolver2D::from_rig(rig, cfg);
    for (&lid, &(v, w)) in initial_vels {
        solver.set_link_velocity(lid, v, w);
    }

    let mut tracks = init_link_tracks_2d(rig, n);
    let mut jtracks: Vec<JointTrack2D> = rig
        .joints
        .iter()
        .map(|j| JointTrack2D {
            joint_id: j.id,
            joint_name: j.name.clone(),
            values: Vec::with_capacity(n),
        })
        .collect();
    let mut peak_torques = vec![0.0f64; rig.joints.len()];
    let mut max_loop_res = 0.0f64;

    // Frame 0 = rest pose
    let rest_poses = solver.link_transforms();
    let rest_angles = solver.link_angles();
    for (tr, (tf, &ang)) in tracks.iter_mut().zip(rest_poses.iter().zip(rest_angles.iter())) {
        tr.positions.push(tf.pos);
        tr.angles.push(ang);
        tr.scales.push(tf.scale);
        tr.shears.push(tf.shear);
    }
    for jt in &mut jtracks {
        jt.values.push(0.0);
    }

    for _ in 1..n {
        let rep = solver.step(rig, dt, motor_drives);
        max_loop_res = max_loop_res.max(rep.max_loop_residual_m);
        for (jid, tau) in rep.joint_torques_nm {
            peak_torques[jid.0] = peak_torques[jid.0].max(tau);
        }
        let poses = solver.link_transforms();
        let angles = solver.link_angles();
        for (tr, (tf, &ang)) in tracks.iter_mut().zip(poses.iter().zip(angles.iter())) {
            tr.positions.push(tf.pos);
            tr.angles.push(ang);
            tr.scales.push(tf.scale);
            tr.shears.push(tf.shear);
        }
        for (ji, jt) in jtracks.iter_mut().enumerate() {
            jt.values.push(rep.joint_values.get(ji).copied().unwrap_or(0.0));
        }
    }

    clip.link_tracks = tracks;
    clip.joint_tracks = jtracks;
    clip.max_loop_residual_m = max_loop_res;
    clip.peak_joint_torques = rig
        .joints
        .iter()
        .enumerate()
        .filter(|&(i, _)| peak_torques[i] > 0.0)
        .map(|(i, j)| (j.name.clone(), peak_torques[i]))
        .collect();
    clip
}

/// Actuate one or more 2D joints through closed-loop `SE(2)` XPBD (supports continuous spins,
/// cyclic ping-pong, gears, pistons, and 4-bar linkages).
#[must_use]
pub fn generate_actuate_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    targets: &[ActuateTarget2D],
    mut xpbd_cfg: XpbdConfig2D,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let dt = duration / ((n - 1).max(1) as f64);

    // Kinematic mechanism actuation disables gravity & rigid contacts unless explicitly requested
    xpbd_cfg.gravity = Vec2::ZERO;
    xpbd_cfg.enable_contacts = false;
    xpbd_cfg.velocity_damping = 0.35;
    xpbd_cfg.angular_damping = 0.35;
    xpbd_cfg.substeps = xpbd_cfg.substeps.max(20);
    xpbd_cfg.iterations_per_substep = xpbd_cfg.iterations_per_substep.max(10);

    let mut solver = XpbdSolver2D::from_rig(rig, xpbd_cfg);
    let mut tracks = init_link_tracks_2d(rig, n);
    let mut jtracks: Vec<JointTrack2D> = rig
        .joints
        .iter()
        .map(|j| JointTrack2D {
            joint_id: j.id,
            joint_name: j.name.clone(),
            values: Vec::with_capacity(n),
        })
        .collect();

    let eval_target = |tgt: &ActuateTarget2D, u: f64| -> f64 {
        if tgt.continuous {
            tgt.from + (tgt.to - tgt.from) * u
        } else if tgt.cyclic || looped {
            let phase = if u <= 0.5 {
                tgt.ease.eval(2.0 * u)
            } else {
                tgt.ease.eval(2.0 * (1.0 - u))
            };
            tgt.from + (tgt.to - tgt.from) * phase
        } else {
            let s = tgt.ease.eval(u);
            tgt.from + (tgt.to - tgt.from) * s
        }
    };

    // Settle initial frame at u=0
    let mut drives = HashMap::new();
    for tgt in targets {
        drives.insert(
            tgt.joint_id,
            JointDrive2D::Position { target: eval_target(tgt, 0.0), compliance: 0.0 },
        );
    }
    let _ = solver.step(rig, dt, &drives);

    let mut max_loop_res = 0.0f64;
    let mut peak_torques = vec![0.0f64; rig.joints.len()];

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        drives.clear();
        for tgt in targets {
            drives.insert(
                tgt.joint_id,
                JointDrive2D::Position { target: eval_target(tgt, u), compliance: 0.0 },
            );
        }
        let rep = solver.step(rig, dt, &drives);
        max_loop_res = max_loop_res.max(rep.max_loop_residual_m);
        for (jid, tau) in rep.joint_torques_nm {
            peak_torques[jid.0] = peak_torques[jid.0].max(tau);
        }
        let mut poses = solver.link_transforms();
        for pc in &rig.path_constraints {
            apply_path_constraint_2d(rig, pc, &mut poses);
        }
        apply_transform_constraints_2d(&rig.transform_constraints, &mut poses);

        let angles = solver.link_angles();
        for (tr, (tf, &ang)) in tracks.iter_mut().zip(poses.iter().zip(angles.iter())) {
            tr.positions.push(tf.pos);
            tr.angles.push(ang);
            tr.scales.push(tf.scale);
            tr.shears.push(tf.shear);
        }
        for (ji, jt) in jtracks.iter_mut().enumerate() {
            jt.values.push(rep.joint_values.get(ji).copied().unwrap_or(0.0));
        }
    }

    clip.link_tracks = tracks;
    clip.joint_tracks = jtracks;
    clip.max_loop_residual_m = max_loop_res;
    clip.peak_joint_torques = rig
        .joints
        .iter()
        .enumerate()
        .filter(|&(i, _)| peak_torques[i] > 0.0)
        .map(|(i, j)| (j.name.clone(), peak_torques[i]))
        .collect();
    clip
}

fn sample_path_2d(path: &[Vec2], u: f64, looped: bool) -> Vec2 {
    if path.is_empty() {
        return Vec2::ZERO;
    }
    if path.len() == 1 {
        return path[0];
    }
    let pts: Vec<Vec2> = if looped && path[0].distance(path[path.len() - 1]) > 1e-6 {
        let mut p = path.to_vec();
        p.push(path[0]);
        p
    } else {
        path.to_vec()
    };
    let segs = pts.len() - 1;
    let scaled = u.clamp(0.0, 1.0) * (segs as f64);
    let i0 = (scaled.floor() as usize).min(segs - 1);
    let frac = scaled - (i0 as f64);
    pts[i0].lerp(pts[i0 + 1], frac)
}

/// Track a 2D end-effector trajectory using Analytic 2-Bone (with soft/stretchy IK),
/// Planar FABRIK, or Buss & Kim SDLS Jacobian IK.
#[must_use]
pub fn generate_ik_track_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    spec: &IkTrack2DSpec,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    let dofs = active_chain_dofs_2d(rig, spec.link);
    let mut q_map: HashMap<JointId, f64> = HashMap::new();

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let target = sample_path_2d(&spec.path, u, looped);

        let mut poses = match spec.solver {
            IkSolver2DKind::TwoBone if dofs.len() >= 2 => {
                // Analytic 2-bone IK on the last 2 revolute joints of the chain
                let d0 = dofs[dofs.len() - 2];
                let d1 = dofs[dofs.len() - 1];
                let base_poses = evaluate_fk_2d(rig, None, &q_map);
                let j0 = &rig.joints[d0.joint_id.0];
                let j1 = &rig.joints[d1.joint_id.0];
                let root_p = base_poses[j0.parent.0].transform_point(j0.anchor_parent);
                let mid_rest = base_poses[j1.parent.0].transform_point(j1.anchor_parent);
                let tip_rest = base_poses[spec.link.0].transform_point(spec.tip_local);
                let l1 = root_p.distance(mid_rest).max(1e-4);
                let l2 = mid_rest.distance(tip_rest).max(1e-4);

                let sol = solve_two_bone_ik_2d(
                    root_p,
                    l1,
                    l2,
                    target,
                    &TwoBone2DConfig {
                        bend_dir: spec.bend_dir,
                        softness: spec.softness,
                        stretch: spec.stretch,
                        max_stretch: spec.max_stretch,
                    },
                );

                let mut out_poses = base_poses;
                // Align link d0.child from root_p -> sol.mid and link d1.child from sol.mid -> sol.end
                let c0 = d0.child;
                let c1 = d1.child;
                let dir0_rest = (mid_rest - root_p).angle();
                let delta0 = angle_diff(dir0_rest, sol.angle1);
                let new_rot0 = out_poses[c0.0].rot.mul(Rot2::from_angle(delta0)).normalize();
                let new_scale0 = Vec2::new(out_poses[c0.0].scale.x * sol.stretch_scale, out_poses[c0.0].scale.y);
                let new_pos0 = root_p - new_rot0.rotate(j0.anchor_child.comp_mul(new_scale0));
                out_poses[c0.0] = Transform2D {
                    pos: new_pos0,
                    rot: new_rot0,
                    scale: new_scale0,
                    shear: Vec2::ZERO,
                };

                let dir1_rest = (tip_rest - mid_rest).angle();
                let delta1 = angle_diff(dir1_rest, sol.angle2);
                let new_rot1 = out_poses[c1.0].rot.mul(Rot2::from_angle(delta1)).normalize();
                let new_scale1 = Vec2::new(out_poses[c1.0].scale.x * sol.stretch_scale, out_poses[c1.0].scale.y);
                let new_pos1 = sol.mid - new_rot1.rotate(j1.anchor_child.comp_mul(new_scale1));
                out_poses[c1.0] = Transform2D {
                    pos: new_pos1,
                    rot: new_rot1,
                    scale: new_scale1,
                    shear: Vec2::ZERO,
                };
                out_poses
            }
            IkSolver2DKind::Fabrik if !dofs.is_empty() => {
                let base_poses = evaluate_fk_2d(rig, None, &q_map);
                let mut pts = Vec::with_capacity(dofs.len() + 1);
                let mut limits = Vec::with_capacity(dofs.len());
                let mut any_limit = false;
                for d in &dofs {
                    let j = &rig.joints[d.joint_id.0];
                    pts.push(base_poses[j.parent.0].transform_point(j.anchor_parent));
                    if let Some(r) = d.range {
                        limits.push(r);
                        any_limit = true;
                    } else {
                        limits.push((-std::f64::consts::PI, std::f64::consts::PI));
                    }
                }
                pts.push(base_poses[spec.link.0].transform_point(spec.tip_local));
                let res = solve_fabrik_2d(
                    &pts,
                    target,
                    &Fabrik2DConfig {
                        max_iterations: 36,
                        tolerance_m: 1e-5,
                        angle_limits_rad: if any_limit { Some(limits) } else { None },
                    },
                );
                let mut out_poses = base_poses;
                for (k, d) in dofs.iter().enumerate() {
                    let j = &rig.joints[d.joint_id.0];
                    let old_dir = (pts[k + 1] - pts[k]).angle();
                    let new_dir = (res.positions[k + 1] - res.positions[k]).angle();
                    let delta = angle_diff(old_dir, new_dir);
                    let new_rot = out_poses[d.child.0].rot.mul(Rot2::from_angle(delta)).normalize();
                    let new_pos = res.positions[k] - new_rot.rotate(j.anchor_child);
                    out_poses[d.child.0] = Transform2D {
                        pos: new_pos,
                        rot: new_rot,
                        scale: out_poses[d.child.0].scale,
                        shear: Vec2::ZERO,
                    };
                }
                out_poses
            }
            _ => {
                let eff = EffectorTarget2D {
                    link: spec.link,
                    tip_local: spec.tip_local,
                    target_world: target,
                    weight: 1.0,
                };
                let res = solve_sdls_ik_2d(
                    rig,
                    None,
                    &q_map,
                    &[eff],
                    &Sdls2DConfig {
                        posture_weight: spec.posture_weight,
                        ..Sdls2DConfig::default()
                    },
                );
                q_map = res.joint_values;
                res.poses
            }
        };

        for pc in &rig.path_constraints {
            apply_path_constraint_2d(rig, pc, &mut poses);
        }
        apply_transform_constraints_2d(&rig.transform_constraints, &mut poses);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Solve multiple simultaneous 2D end-effector trajectories on the same rig in a single clip
/// via multi-target Buss & Kim SDLS Jacobian IK (falls back to `generate_ik_track_2d` when `specs.len() == 1`).
#[must_use]
pub fn generate_ik_track_multi_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    specs: &[IkTrack2DSpec],
) -> Clip2D {
    if specs.len() == 1 {
        return generate_ik_track_2d(rig, name, duration, fps, looped, &specs[0]);
    }
    let mut clip = Clip2D::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);
    let mut q_map: HashMap<JointId, f64> = HashMap::new();
    let posture_weight = specs.first().map(|s| s.posture_weight).unwrap_or(0.04);

    let sdls_cfg = Sdls2DConfig {
        posture_weight,
        ..Sdls2DConfig::default()
    };

    // For looped clips, warm up one full cycle so redundant null-space DOFs settle onto the periodic orbit
    if looped && n >= 2 {
        for fi in 0..(n - 1) {
            let u = (fi as f64) / ((n - 1) as f64);
            let targets: Vec<EffectorTarget2D> = specs
                .iter()
                .map(|sp| EffectorTarget2D {
                    link: sp.link,
                    tip_local: sp.tip_local,
                    target_world: sample_path_2d(&sp.path, u, true),
                    weight: 1.0,
                })
                .collect();
            let res = solve_sdls_ik_2d(rig, None, &q_map, &targets, &sdls_cfg);
            q_map = res.joint_values;
        }
    }

    let mut q_frames: Vec<HashMap<JointId, f64>> = Vec::with_capacity(n);
    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let targets: Vec<EffectorTarget2D> = specs
            .iter()
            .map(|sp| EffectorTarget2D {
                link: sp.link,
                tip_local: sp.tip_local,
                target_world: sample_path_2d(&sp.path, u, looped),
                weight: 1.0,
            })
            .collect();
        let res = solve_sdls_ik_2d(rig, None, &q_map, &targets, &sdls_cfg);
        q_map = res.joint_values;
        q_frames.push(q_map.clone());
    }

    // Eliminate any tiny remaining redundant-DOF seam drift on looped clips
    if looped && n >= 2 {
        let q0 = q_frames[0].clone();
        let q_end = q_frames[n - 1].clone();
        for (fi, qf) in q_frames.iter_mut().enumerate() {
            let u = (fi as f64) / ((n - 1) as f64);
            for (jid, val) in qf.iter_mut() {
                let d = q_end.get(jid).copied().unwrap_or(0.0) - q0.get(jid).copied().unwrap_or(0.0);
                *val -= u * d;
            }
        }
    }

    for qf in &q_frames {
        let mut poses = evaluate_fk_2d(rig, None, qf);
        for pc in &rig.path_constraints {
            apply_path_constraint_2d(rig, pc, &mut poses);
        }
        apply_transform_constraints_2d(&rig.transform_constraints, &mut poses);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Apply area-preserving (`sx * sy = 1`) velocity/acceleration-driven squash & stretch on selected bones.
pub fn apply_squash_stretch_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    bone_ids: &[LinkId],
    amount: f64,
) {
    let n = clip.num_frames();
    if n < 3 || amount.abs() < 1e-6 {
        return;
    }
    let dt = clip.duration / ((n - 1) as f64);
    let targets: Vec<LinkId> = if bone_ids.is_empty() {
        rig.links.iter().filter(|l| !l.is_static).map(|l| l.id).collect()
    } else {
        bone_ids.to_vec()
    };

    for tr in &mut clip.link_tracks {
        if !targets.contains(&tr.link_id) {
            continue;
        }
        let pos = tr.positions.clone();
        for i in 0..n {
            let p_prev = pos[i.saturating_sub(1)];
            let p_next = pos[(i + 1).min(n - 1)];
            let vel = (p_next - p_prev) / (2.0 * dt);
            let p_cur = pos[i];
            let acc = if i > 0 && i + 1 < n {
                (pos[i + 1] - p_cur * 2.0 + pos[i - 1]) / (dt * dt)
            } else {
                Vec2::ZERO
            };
            // Stretch along velocity magnitude, squash on sharp upward/downward deceleration
            let stretch_raw = (vel.length() * 0.12 - acc.y * 0.015) * amount;
            let sx = (1.0 + stretch_raw).clamp(0.72, 1.38);
            let sy = 1.0 / sx; // exact 2D area conservation
            tr.scales[i] = Vec2::new(tr.scales[i].x * sx, tr.scales[i].y * sy);
        }
    }
}

/// Apply 2D critically-damped angular secondary dynamics (capes, hair, tails, scarves)
/// strictly one-way from parent animation without feeding back into the parent bone.
pub fn apply_secondary_chain_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    chain: &[LinkId],
    halflife: f64,
    gravity: Vec2,
    wind: Vec2,
) {
    let n = clip.num_frames();
    if chain.is_empty() || n < 2 {
        return;
    }
    let dt = clip.duration / ((n - 1) as f64);
    let hl = halflife.max(0.01);

    for (ci, &bid) in chain.iter().enumerate() {
        // Find parent joint driving this bone's root anchor
        let Some(j) = rig.joints.iter().find(|j| j.child == bid && !j.is_loop_closure) else {
            continue;
        };
        let parent_id = j.parent;
        let Some(p_idx) = clip.link_tracks.iter().position(|t| t.link_id == parent_id) else {
            continue;
        };
        let Some(c_idx) = clip.link_tracks.iter().position(|t| t.link_id == bid) else {
            continue;
        };

        let p_positions = clip.link_tracks[p_idx].positions.clone();
        let p_angles = clip.link_tracks[p_idx].angles.clone();
        let p_scales = clip.link_tracks[p_idx].scales.clone();

        let len = rig.links[bid.0].bone_length.unwrap_or(0.2);
        let rest_ang = rig.links[bid.0].rest_world.rot.angle();
        // Gravity drapes capes/hair downward naturally while wind & parent velocity billow them
        let force_dir = gravity * 0.20 + wind * 0.45;
        let flutter_omega = if clip.looped {
            2.0 * std::f64::consts::PI * (1.5 * clip.duration).round().max(1.0) / clip.duration.max(1e-4)
        } else {
            7.5
        };

        let mut ang = clip.link_tracks[c_idx].angles[0];
        let mut omega = 0.0;

        let compute_target_angle =
            |fi: usize, cur_ang: f64, p_pos: &[Vec2], p_ang: &[f64]| -> f64 {
                let v_parent = if fi > 0 {
                    (p_pos[fi] - p_pos[fi - 1]) / dt
                } else if clip.looped && n > 1 {
                    (p_pos[n - 1] - p_pos[n - 2]) / dt
                } else if n > 1 {
                    (p_pos[1] - p_pos[0]) / dt
                } else {
                    Vec2::ZERO
                };
                let rest_dir = Rot2::from_angle(p_ang[fi] + j.rest_rel_angle).rotate(Vec2::X);
                let t = clip.times[fi];
                let flutter = Vec2::new(
                    0.0,
                    (t * flutter_omega + (ci as f64) * 1.1).sin() * 0.16 * (1.0 + wind.length()),
                );
                let combined =
                    rest_dir * 0.35 - v_parent * (0.22 + 0.08 * ci as f64) + force_dir + flutter;
                let raw = if combined.length_sq() > 1e-8 {
                    combined.angle()
                } else {
                    rest_ang
                };
                cur_ang + angle_diff(cur_ang, raw)
            };

        if clip.looped {
            // Warm up 3 full periods for exact periodic steady-state across frame 0 <-> N-1
            for _ in 0..3 {
                for fi in 0..(n - 1) {
                    let target_a = compute_target_angle(fi, ang, &p_positions, &p_angles);
                    let (na, nw) = spring_follow_angle(ang, omega, target_a, hl, dt);
                    ang = na;
                    omega = nw;
                }
            }
        }

        let mut out_pos = Vec::with_capacity(n);
        let mut out_ang = Vec::with_capacity(n);
        for fi in 0..n {
            if fi > 0 || !clip.looped {
                let target_a = compute_target_angle(fi, ang, &p_positions, &p_angles);
                let (na, nw) = spring_follow_angle(ang, omega, target_a, hl, dt);
                ang = na;
                omega = nw;
            }
            let p_tf = Transform2D {
                pos: p_positions[fi],
                rot: Rot2::from_angle(p_angles[fi]),
                scale: p_scales[fi],
                shear: Vec2::ZERO,
            };
            let anchor_w = p_tf.transform_point(j.anchor_parent);
            let rot = Rot2::from_angle(ang);
            let pos = anchor_w - rot.rotate(j.anchor_child);
            out_pos.push(pos);
            out_ang.push(ang);
        }

        if clip.looped {
            let err_a = out_ang[0] - out_ang[n - 1];
            for fi in 0..n {
                let u = (fi as f64) / ((n - 1) as f64);
                let w = u * u * (3.0 - 2.0 * u);
                out_ang[fi] += err_a * w;
                let p_tf = Transform2D {
                    pos: p_positions[fi],
                    rot: Rot2::from_angle(p_angles[fi]),
                    scale: p_scales[fi],
                    shear: Vec2::ZERO,
                };
                let anchor_w = p_tf.transform_point(j.anchor_parent);
                out_pos[fi] = anchor_w - Rot2::from_angle(out_ang[fi]).rotate(j.anchor_child);
            }
        }

        let _ = len;
        clip.link_tracks[c_idx].positions = out_pos;
        clip.link_tracks[c_idx].angles = out_ang;
    }
}

/// Apply explicit pose keyframes onto a [`Clip2D`] (smoothly interpolating between keyframes)
/// and record optional draw-order swap events.
pub fn apply_keyframes_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    keyframes: &[Keyframe2DSpec],
    draw_orders: &[DrawOrderEvent2D],
) {
    let n = clip.num_frames();
    if clip.link_tracks.is_empty() {
        let mut tracks = init_link_tracks_2d(rig, n);
        let rest: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
        for _ in 0..n {
            push_frame_poses_2d(&mut tracks, &rest);
        }
        clip.link_tracks = tracks;
    }

    // Group keyframes by link and sort by time
    let mut by_link: HashMap<LinkId, Vec<&Keyframe2DSpec>> = HashMap::new();
    for kf in keyframes {
        by_link.entry(kf.link).or_default().push(kf);
    }
    for list in by_link.values_mut() {
        list.sort_by(|a, b| a.time.total_cmp(&b.time));
    }

    for (lid, kfs) in by_link {
        let Some(tr) = clip.link_tracks.iter_mut().find(|t| t.link_id == lid) else {
            continue;
        };
        let rest = rig.links[lid.0].rest_world;
        let rest_a = rest.rot.angle();
        for (fi, &t) in clip.times.iter().enumerate() {
            // Find bracketing keyframes (or rest at t=0)
            let mut prev_t = 0.0;
            let mut prev_p = rest.pos;
            let mut prev_a = rest_a;
            let mut prev_s = rest.scale;
            let mut prev_sh = rest.shear;

            let mut next_t = clip.duration;
            let mut next_p = prev_p;
            let mut next_a = prev_a;
            let mut next_s = prev_s;
            let mut next_sh = prev_sh;
            let mut ease = EaseMode::Smoothstep;
            let mut found_next = false;

            for kf in &kfs {
                if kf.time <= t + 1e-9 {
                    prev_t = kf.time;
                    if let Some(p) = kf.pos { prev_p = p; }
                    if let Some(a) = kf.angle { prev_a = a; }
                    if let Some(s) = kf.scale { prev_s = s; }
                    if let Some(sh) = kf.shear { prev_sh = sh; }
                } else if !found_next {
                    next_t = kf.time;
                    next_p = kf.pos.unwrap_or(prev_p);
                    next_a = kf.angle.unwrap_or(prev_a);
                    next_s = kf.scale.unwrap_or(prev_s);
                    next_sh = kf.shear.unwrap_or(prev_sh);
                    ease = kf.ease;
                    found_next = true;
                }
            }
            if !found_next {
                next_p = prev_p;
                next_a = prev_a;
                next_s = prev_s;
                next_sh = prev_sh;
            }
            let span = (next_t - prev_t).max(1e-9);
            let alpha = ease.eval(((t - prev_t) / span).clamp(0.0, 1.0));
            tr.positions[fi] = prev_p.lerp(next_p, alpha);
            tr.angles[fi] = prev_a + (next_a - prev_a) * alpha;
            tr.scales[fi] = prev_s.lerp(next_s, alpha);
            tr.shears[fi] = prev_sh.lerp(next_sh, alpha);
        }
    }

    for ev in draw_orders {
        clip.draw_order_events.push(ev.clone());
    }
    clip.draw_order_events
        .sort_by(|a, b| a.time.total_cmp(&b.time));
    let _ = JointKind2D::Fixed;
}
