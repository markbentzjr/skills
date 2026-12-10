use crate::spring::{spring_follow_quat, spring_follow_vec3};
use bonedry_core::{Axis, Clip, JointId, JointTrack, LinkId, LinkTrack, Quat, RigGraph, Transform, Vec3};
use bonedry_solve::{
    solve_sdls_ik, EffectorTarget, JointDrive, SdlsConfig, SecondaryTask, XpbdConfig, XpbdSolver,
};
use std::collections::HashMap;
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EaseMode {
    Linear,
    Cubic,
    Smoothstep,
    Sine,
}

impl EaseMode {
    pub fn eval(self, u: f64) -> f64 {
        let u = u.clamp(0.0, 1.0);
        match self {
            EaseMode::Linear => u,
            EaseMode::Cubic => {
                if u < 0.5 {
                    4.0 * u * u * u
                } else {
                    1.0 - (-2.0 * u + 2.0).powi(3) * 0.5
                }
            }
            EaseMode::Smoothstep => u * u * (3.0 - 2.0 * u),
            EaseMode::Sine => 0.5 * (1.0 - (PI * u).cos()),
        }
    }

    pub fn parse(s: &str) -> Self {
        match s {
            "linear" => EaseMode::Linear,
            "cubic" => EaseMode::Cubic,
            "sine" => EaseMode::Sine,
            _ => EaseMode::Smoothstep,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExplodeAxis {
    Auto,
    Axis(Axis),
}

fn init_link_tracks(rig: &RigGraph, num_frames: usize) -> Vec<LinkTrack> {
    rig.links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(num_frames),
            rotations: Vec::with_capacity(num_frames),
            scales: Vec::with_capacity(num_frames),
        })
        .collect()
}

fn push_frame_poses(tracks: &mut [LinkTrack], poses: &[Transform]) {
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

/// Deterministic exploded assembly clip along parent->child or explicit axis.
/// When `looped == true`, expands out and returns smoothly with zero velocity seam jump.
pub fn generate_explode(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    axis: ExplodeAxis,
    factor: f64,
    ease: EaseMode,
) -> Clip {
    let mut clip = Clip::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);

    let root_pos = rig
        .links
        .get(rig.root.0)
        .map(|l| l.rest_world.pos)
        .unwrap_or(Vec3::ZERO);

    let dirs: Vec<Vec3> = rig
        .links
        .iter()
        .enumerate()
        .map(|(i, l)| {
            if l.id == rig.root {
                return Vec3::ZERO;
            }
            match axis {
                ExplodeAxis::Axis(a) => a.unit() * ((i as f64) * 0.15 * factor),
                ExplodeAxis::Auto => {
                    let delta = l.rest_world.pos - root_pos;
                    if delta.length() > 1e-5 {
                        delta * (factor - 1.0).max(0.2)
                    } else {
                        Vec3::Z * (0.12 * (i as f64) * factor)
                    }
                }
            }
        })
        .collect();

    for &t in &clip.times {
        let u = (t / clip.duration).clamp(0.0, 1.0);
        let phase = if looped {
            // C^1 smooth out-and-back: 0.5 * (1 - cos(2*pi*u)) has zero vel at u=0 and u=1!
            0.5 * (1.0 - (2.0 * PI * u).cos())
        } else {
            ease.eval(u)
        };
        let poses: Vec<Transform> = rig
            .links
            .iter()
            .enumerate()
            .map(|(i, l)| Transform {
                pos: l.rest_world.pos + dirs[i] * phase,
                rot: l.rest_world.rot,
                scale: l.rest_world.scale,
            })
            .collect();
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Smooth orbital turntable rotation of the entire assembly around `axis` centered on assembly CoM.
pub fn generate_turntable(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    turns: f64,
    axis: Axis,
) -> Clip {
    let looped = (turns - turns.round()).abs() < 1e-6 && turns.abs() >= 1.0;
    let mut clip = Clip::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);

    let mut pivot = Vec3::ZERO;
    if !rig.links.is_empty() {
        for l in &rig.links {
            pivot += l.rest_world.pos;
        }
        pivot = pivot / (rig.links.len() as f64);
    }
    let ax = axis.unit();

    for &t in &clip.times {
        let u = (t / clip.duration).clamp(0.0, 1.0);
        let angle = 2.0 * PI * turns * u;
        let q_turn = Quat::from_axis_angle(ax, angle);
        let poses: Vec<Transform> = rig
            .links
            .iter()
            .map(|l| {
                let rel = l.rest_world.pos - pivot;
                Transform {
                    pos: pivot + q_turn.rotate_vec3(rel),
                    rot: q_turn.mul(l.rest_world.rot).normalize(),
                    scale: l.rest_world.scale,
                }
            })
            .collect();
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

#[derive(Debug, Clone)]
pub struct ActuateTarget {
    pub joint_id: JointId,
    pub from: f64,
    pub to: f64,
    pub ease: EaseMode,
    /// If true, smoothly cycles `from -> to -> from` (or continuous ramp if `continuous == true`).
    pub cyclic: bool,
    pub continuous: bool,
}

/// Drive one or more joints/pistons through the Müller XPBD solver so closed-loop 4-bar linkages,
/// pistons, and gear-coupled slaves follow with `< 1e-5 m` residual.
pub fn generate_actuate(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    targets: &[ActuateTarget],
    xpbd_config: XpbdConfig,
) -> Clip {
    let mut clip = Clip::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);
    let mut joint_tracks: Vec<JointTrack> = rig
        .joints
        .iter()
        .map(|j| JointTrack {
            joint_id: j.id,
            joint_name: j.name.clone(),
            values: Vec::with_capacity(n),
        })
        .collect();

    let mut solver = XpbdSolver::from_rig(rig, xpbd_config);
    let dt = if n > 1 { clip.duration / ((n - 1) as f64) } else { 1.0 / 60.0 };

    let mut max_loop_res = 0.0f64;
    let mut peak_torques = vec![0.0f64; rig.joints.len()];

    let eval_drives = |u: f64| -> HashMap<JointId, JointDrive> {
        let mut map = HashMap::new();
        for tgt in targets {
            let val = if tgt.continuous {
                tgt.from + (tgt.to - tgt.from) * u
            } else if tgt.cyclic {
                // C^infinity smooth cyclic sine wave: from -> to -> from
                let s = 0.5 * (1.0 - (2.0 * PI * u).cos());
                tgt.from + (tgt.to - tgt.from) * s
            } else {
                let s = tgt.ease.eval(u);
                tgt.from + (tgt.to - tgt.from) * s
            };
            map.insert(
                tgt.joint_id,
                JointDrive::Position { target: val, compliance: 0.0 },
            );
        }
        map
    };

    // Settle initial frame cleanly before recording
    let init_drives = eval_drives(0.0);
    for _ in 0..4 {
        solver.step(rig, dt, &init_drives);
    }

    for (frame_idx, &t) in clip.times.iter().enumerate() {
        let u = (t / clip.duration).clamp(0.0, 1.0);
        let drives = eval_drives(u);
        let rep = if frame_idx == 0 {
            solver.step(rig, dt, &drives)
        } else {
            solver.step(rig, dt, &drives)
        };
        max_loop_res = max_loop_res.max(rep.max_loop_residual_m);
        for (jid, tau) in rep.joint_torques_nm {
            if tau > peak_torques[jid.0] {
                peak_torques[jid.0] = tau;
            }
        }
        for (j_idx, &ang) in rep.joint_angles.iter().enumerate() {
            joint_tracks[j_idx].values.push(ang);
        }
        let poses = solver.link_world_transforms();
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip.joint_tracks = joint_tracks;
    clip.max_loop_residual_m = max_loop_res;
    clip.peak_joint_torques = rig
        .joints
        .iter()
        .enumerate()
        .map(|(i, j)| (j.name.clone(), peak_torques[i]))
        .collect();
    clip
}

#[derive(Debug, Clone)]
pub struct IkTrackSpec {
    pub link_id: LinkId,
    pub local_tip: Vec3,
    pub waypoints: Vec<Vec3>,
    pub posture_weight: f64,
    pub sdls_config: SdlsConfig,
}

fn sample_polyline(pts: &[Vec3], u: f64) -> Vec3 {
    if pts.is_empty() {
        return Vec3::ZERO;
    }
    if pts.len() == 1 {
        return pts[0];
    }
    let segs = pts.len() - 1;
    let scaled = u.clamp(0.0, 1.0) * (segs as f64);
    let idx = (scaled.floor() as usize).min(segs - 1);
    let local_u = (scaled - (idx as f64)).clamp(0.0, 1.0);
    // Smoothstep per segment to avoid velocity corners
    let s = local_u * local_u * (3.0 - 2.0 * local_u);
    pts[idx].lerp(pts[idx + 1], s)
}

/// Generate an IK path-tracking clip solved via Buss & Kim SDLS (+ null-space posture regularization),
/// followed by XPBD projection if closed-loop constraints exist in `rig`.
pub fn generate_ik_track(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    spec: &IkTrackSpec,
) -> Clip {
    let mut clip = Clip::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);
    let mut joint_tracks: Vec<JointTrack> = rig
        .joints
        .iter()
        .map(|j| JointTrack {
            joint_id: j.id,
            joint_name: j.name.clone(),
            values: Vec::with_capacity(n),
        })
        .collect();

    let mut q_prev = vec![0.0; rig.joints.len()];
    let rest_angles = vec![0.0; rig.joints.len()];
    let secondary = if spec.posture_weight > 0.0 {
        Some(SecondaryTask { rest_angles, gain: spec.posture_weight })
    } else {
        None
    };

    let has_loops = !rig.equalities.is_empty()
        || !rig.pistons.is_empty()
        || rig.joints.iter().any(|j| j.is_loop_closure);
    let mut xpbd = if has_loops {
        Some(XpbdSolver::from_rig(rig, XpbdConfig::default()))
    } else {
        None
    };
    let dt = if n > 1 { clip.duration / ((n - 1) as f64) } else { 1.0 / 60.0 };
    let mut max_loop_res = 0.0f64;

    for &t in &clip.times {
        let u = (t / clip.duration).clamp(0.0, 1.0);
        let tgt_pos = sample_polyline(&spec.waypoints, u);
        let targets = vec![EffectorTarget {
            link_id: spec.link_id,
            local_tip: spec.local_tip,
            target_world: tgt_pos,
            weight: 1.0,
        }];
        let res = solve_sdls_ik(rig, &q_prev, &targets, secondary.as_ref(), &spec.sdls_config);
        q_prev = res.joint_values.clone();

        let poses = if let Some(ref mut solver) = xpbd {
            solver.set_link_poses(rig, &res.link_transforms);
            let mut drives = HashMap::new();
            for (ji, &val) in q_prev.iter().enumerate() {
                if !rig.joints[ji].is_loop_closure {
                    drives.insert(
                        JointId(ji),
                        JointDrive::Position { target: val, compliance: 1e-6 },
                    );
                }
            }
            let rep = solver.step(rig, dt, &drives);
            max_loop_res = max_loop_res.max(rep.max_loop_residual_m);
            solver.link_world_transforms()
        } else {
            res.link_transforms
        };

        for (ji, &v) in q_prev.iter().enumerate() {
            joint_tracks[ji].values.push(v);
        }
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip.joint_tracks = joint_tracks;
    clip.max_loop_residual_m = max_loop_res;
    clip
}

/// Apply Holden (2021) exact R^3 + SO(3) critically damped spring smoothing to every track in `clip`.
/// For looped clips, runs a 1-cycle warm-up pass so the seam stays C^1 smooth.
pub fn smooth_clip_spring(clip: &Clip, halflife: f64) -> Clip {
    let mut out = clip.clone();
    let n = clip.times.len();
    if n < 2 || halflife <= 1e-6 {
        return out;
    }

    for tr in &mut out.link_tracks {
        let orig_pos = tr.positions.clone();
        let orig_rot = tr.rotations.clone();
        if orig_pos.len() != n {
            continue;
        }
        let mut p = orig_pos[0];
        let mut v = Vec3::ZERO;
        let mut q = orig_rot[0];
        let mut w = Vec3::ZERO;

        // Warm-up pass for looped clips so start state matches steady-state cyclic trajectory
        if clip.looped {
            for i in 1..n {
                let dt = (clip.times[i] - clip.times[i - 1]).max(1e-6);
                let (pn, vn) = spring_follow_vec3(p, v, orig_pos[i], halflife, dt);
                let (qn, wn) = spring_follow_quat(q, w, orig_rot[i], halflife, dt);
                p = pn;
                v = vn;
                q = qn;
                w = wn;
            }
        }

        let mut new_pos = Vec::with_capacity(n);
        let mut new_rot = Vec::with_capacity(n);
        new_pos.push(p);
        new_rot.push(q);
        for i in 1..n {
            let dt = (clip.times[i] - clip.times[i - 1]).max(1e-6);
            let (pn, vn) = spring_follow_vec3(p, v, orig_pos[i], halflife, dt);
            let (qn, wn) = spring_follow_quat(q, w, orig_rot[i], halflife, dt);
            p = pn;
            v = vn;
            q = qn;
            w = wn;
            new_pos.push(p);
            new_rot.push(q);
        }
        if clip.looped && n >= 2 {
            new_pos[n - 1] = new_pos[0];
            new_rot[n - 1] = new_rot[0].align_hemisphere(new_rot[n - 2]);
        }
        tr.positions = new_pos;
        tr.rotations = new_rot;
    }
    out
}
