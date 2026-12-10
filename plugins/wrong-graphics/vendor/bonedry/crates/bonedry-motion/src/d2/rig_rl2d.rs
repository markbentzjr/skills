//! Generic Arbitrary-Rig 2D RL Environment & Pure-Rust MLP Policy Rollout (`bonedry-motion::d2::rig_rl2d`).
//!
//! Compiles ANY [`Rig2D`] into a fast, zero-allocation pure-Rust 2D RL environment (5–10M+ raw steps/sec
//! via `bonedry-puffer`) with exact 2D FK, joint limits, obstacle circles, and Bollo quintic policy blending.

use crate::balance_rl::PolicyMlp;
use crate::d2::inertialize::transition_inertial_quintic_2d;
use crate::d2::procedural::{init_link_tracks_2d, push_frame_poses_2d};
use bonedry_core::{Clip2D, JointId, JointKind2D, LinkId, Rig2D, Vec2};
use bonedry_solve::{active_chain_dofs_2d, evaluate_fk_2d};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Serialized 2D RL specification embedded inside `.puffer2d.py` and compiled into `RigRl2DEnv`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigRl2DSpec {
    pub rig_name: String,
    pub end_effector_link: usize,
    pub end_effector_tip: [f64; 2],
    pub dof_joint_ids: Vec<usize>,
    pub joint_limits: Vec<[f64; 2]>,
    pub joint_is_prismatic: Vec<bool>,
    pub link_rest_pos: Vec<[f64; 2]>,
    pub link_rest_angle: Vec<f64>,
    pub joint_parents: Vec<usize>,
    pub joint_children: Vec<usize>,
    pub joint_anchor_parent: Vec<[f64; 2]>,
    pub joint_anchor_child: Vec<[f64; 2]>,
    pub joint_axis_parent: Vec<[f64; 2]>,
    pub joint_rest_rel_angle: Vec<f64>,
    pub obstacle_circles: Vec<[f64; 3]>, // (x, y, radius)
    pub target_box: [f64; 4],            // [min_x, max_x, min_y, max_y]
    pub max_steps: usize,
    pub dt: f64,
}

impl RigRl2DSpec {
    /// Compile any [`Rig2D`] into a self-contained [`RigRl2DSpec`].
    #[must_use]
    pub fn from_rig(rig: &Rig2D, end_effector: Option<LinkId>) -> Self {
        let ee = end_effector.unwrap_or_else(|| {
            rig.links
                .iter()
                .rev()
                .find(|l| !l.is_static)
                .map(|l| l.id)
                .unwrap_or(rig.root)
        });
        let dofs = active_chain_dofs_2d(rig, ee);
        let tip_local = Vec2::new(rig.links[ee.0].bone_length.unwrap_or(0.0), 0.0);

        // Compute reachable radius for target sampling box
        let root_p = rig.links[rig.root.0].rest_world.pos;
        let ee_p = rig.links[ee.0].rest_world.transform_point(tip_local);
        let reach = root_p.distance(ee_p).max(0.35);

        let mut obstacles = Vec::new();
        for l in &rig.links {
            if l.is_static && l.id != rig.root {
                let bb = l
                    .mesh
                    .as_ref()
                    .map(|m| m.aabb())
                    .unwrap_or_else(|| bonedry_core::Aabb2::from_point(Vec2::ZERO));
                let c = l.rest_world.transform_point(bb.center());
                let r = (0.5 * bb.diagonal()).max(0.04);
                obstacles.push([c.x, c.y, r]);
            }
        }

        Self {
            rig_name: rig.name.clone(),
            end_effector_link: ee.0,
            end_effector_tip: tip_local.to_array(),
            dof_joint_ids: dofs.iter().map(|d| d.joint_id.0).collect(),
            joint_limits: dofs
                .iter()
                .map(|d| {
                    let (lo, hi) = d.range.unwrap_or((-std::f64::consts::PI, std::f64::consts::PI));
                    [lo, hi]
                })
                .collect(),
            joint_is_prismatic: dofs.iter().map(|d| d.is_prismatic).collect(),
            link_rest_pos: rig.links.iter().map(|l| l.rest_world.pos.to_array()).collect(),
            link_rest_angle: rig.links.iter().map(|l| l.rest_world.rot.angle()).collect(),
            joint_parents: rig.joints.iter().map(|j| j.parent.0).collect(),
            joint_children: rig.joints.iter().map(|j| j.child.0).collect(),
            joint_anchor_parent: rig.joints.iter().map(|j| j.anchor_parent.to_array()).collect(),
            joint_anchor_child: rig.joints.iter().map(|j| j.anchor_child.to_array()).collect(),
            joint_axis_parent: rig.joints.iter().map(|j| j.axis_parent.to_array()).collect(),
            joint_rest_rel_angle: rig.joints.iter().map(|j| j.rest_rel_angle).collect(),
            obstacle_circles: obstacles,
            target_box: [
                root_p.x - 0.85 * reach,
                root_p.x + 0.85 * reach,
                (root_p.y - 0.5 * reach).max(rig.ground_y.unwrap_or(-10.0) + 0.05),
                root_p.y + 0.85 * reach,
            ],
            max_steps: 200,
            dt: 1.0 / 60.0,
        }
    }

    #[must_use]
    pub fn act_dim(&self) -> usize {
        self.dof_joint_ids.len().max(1)
    }

    #[must_use]
    pub fn obs_dim(&self) -> usize {
        // [q (n), dq (n), ee_xy (2), target_xy (2), delta_xy (2)]
        self.dof_joint_ids.len() * 2 + 6
    }
}

/// Fast, allocation-free 2D RL environment compiled from [`RigRl2DSpec`].
#[derive(Debug, Clone)]
pub struct RigRl2DEnv {
    pub spec: RigRl2DSpec,
    pub q: Vec<f64>,
    pub dq: Vec<f64>,
    pub target: Vec2,
    pub step_idx: usize,
    pub rng_state: u64,
    link_pos: Vec<Vec2>,
    link_ang: Vec<f64>,
}

impl RigRl2DEnv {
    #[must_use]
    pub fn new(spec: RigRl2DSpec, seed: u64) -> Self {
        let n_dof = spec.dof_joint_ids.len();
        let n_links = spec.link_rest_pos.len();
        let mut env = Self {
            spec,
            q: vec![0.0; n_dof],
            dq: vec![0.0; n_dof],
            target: Vec2::ZERO,
            step_idx: 0,
            rng_state: seed.wrapping_add(0x9E37_79B9_7F4A_7C15),
            link_pos: vec![Vec2::ZERO; n_links],
            link_ang: vec![0.0; n_links],
        };
        env.reset(seed, None);
        env
    }

    fn next_u64(&mut self) -> u64 {
        self.rng_state = self
            .rng_state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        self.rng_state
    }

    fn rand_uniform(&mut self, lo: f64, hi: f64) -> f64 {
        let u = ((self.next_u64() >> 11) as f64) / ((1u64 << 53) as f64);
        lo + (hi - lo) * u
    }

    pub fn reset(&mut self, seed: u64, explicit_target: Option<Vec2>) {
        self.rng_state = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
        self.step_idx = 0;
        for i in 0..self.q.len() {
            let [lo, hi] = self.spec.joint_limits[i];
            self.q[i] = self.rand_uniform(lo * 0.2, hi * 0.2);
            self.dq[i] = 0.0;
        }
        self.target = explicit_target.unwrap_or_else(|| {
            let [x0, x1, y0, y1] = self.spec.target_box;
            Vec2::new(self.rand_uniform(x0, x1), self.rand_uniform(y0, y1))
        });
        self.update_fk();
    }

    fn update_fk(&mut self) {
        let n_links = self.spec.link_rest_pos.len();
        for i in 0..n_links {
            self.link_pos[i] = Vec2::new(self.spec.link_rest_pos[i][0], self.spec.link_rest_pos[i][1]);
            self.link_ang[i] = self.spec.link_rest_angle[i];
        }
        for (di, &jid) in self.spec.dof_joint_ids.iter().enumerate() {
            let p = self.spec.joint_parents[jid];
            let c = self.spec.joint_children[jid];
            let ap = Vec2::new(self.spec.joint_anchor_parent[jid][0], self.spec.joint_anchor_parent[jid][1]);
            let ac = Vec2::new(self.spec.joint_anchor_child[jid][0], self.spec.joint_anchor_child[jid][1]);
            let (sp, cp) = self.link_ang[p].sin_cos();
            let anchor_w = self.link_pos[p] + Vec2::new(cp * ap.x - sp * ap.y, sp * ap.x + cp * ap.y);
            if self.spec.joint_is_prismatic[di] {
                let ax = Vec2::new(self.spec.joint_axis_parent[jid][0], self.spec.joint_axis_parent[jid][1]);
                let ax_w = Vec2::new(cp * ax.x - sp * ax.y, sp * ax.x + cp * ax.y);
                let ang_c = self.link_ang[p] + self.spec.joint_rest_rel_angle[jid];
                let (sc, cc) = ang_c.sin_cos();
                self.link_ang[c] = ang_c;
                self.link_pos[c] =
                    anchor_w + ax_w * self.q[di] - Vec2::new(cc * ac.x - sc * ac.y, sc * ac.x + cc * ac.y);
            } else {
                let ang_c = self.link_ang[p] + self.spec.joint_rest_rel_angle[jid] + self.q[di];
                let (sc, cc) = ang_c.sin_cos();
                self.link_ang[c] = ang_c;
                self.link_pos[c] = anchor_w - Vec2::new(cc * ac.x - sc * ac.y, sc * ac.x + cc * ac.y);
            }
        }
    }

    #[must_use]
    pub fn end_effector_pos(&self) -> Vec2 {
        let ee = self.spec.end_effector_link;
        let tip = Vec2::new(self.spec.end_effector_tip[0], self.spec.end_effector_tip[1]);
        let (s, c) = self.link_ang[ee].sin_cos();
        self.link_pos[ee] + Vec2::new(c * tip.x - s * tip.y, s * tip.x + c * tip.y)
    }

    pub fn write_obs(&self, out: &mut [f32]) {
        let mut idx = 0;
        for &v in &self.q {
            out[idx] = v as f32;
            idx += 1;
        }
        for &v in &self.dq {
            out[idx] = (v * 0.1) as f32;
            idx += 1;
        }
        let ee = self.end_effector_pos();
        let d = self.target - ee;
        out[idx] = ee.x as f32;
        out[idx + 1] = ee.y as f32;
        out[idx + 2] = self.target.x as f32;
        out[idx + 3] = self.target.y as f32;
        out[idx + 4] = d.x as f32;
        out[idx + 5] = d.y as f32;
    }

    /// Step the 2D RL environment with normalized actions `[-1, 1]`. Returns `(reward, done)`.
    pub fn step(&mut self, actions: &[f32]) -> (f32, bool) {
        let dt = self.spec.dt;
        let mut act_pen = 0.0;
        for i in 0..self.q.len() {
            let a = actions.get(i).copied().unwrap_or(0.0).clamp(-1.0, 1.0) as f64;
            act_pen += a * a;
            let max_speed = if self.spec.joint_is_prismatic[i] { 1.5 } else { 5.0 };
            let target_dq = a * max_speed;
            self.dq[i] = self.dq[i] * 0.65 + target_dq * 0.35;
            let [lo, hi] = self.spec.joint_limits[i];
            self.q[i] = (self.q[i] + self.dq[i] * dt).clamp(lo, hi);
        }
        self.update_fk();
        self.step_idx += 1;

        let ee = self.end_effector_pos();
        let dist = ee.distance(self.target);
        let mut obs_pen = 0.0;
        for &[ox, oy, or] in &self.spec.obstacle_circles {
            let d = ee.distance(Vec2::new(ox, oy)) - or;
            if d < 0.04 {
                obs_pen += (0.04 - d) * 25.0;
            }
        }
        let reach_bonus = if dist < 0.03 { 2.0 } else { 0.0 };
        let reward = (-dist * 2.5 + reach_bonus - 0.01 * act_pen - obs_pen) as f32;
        let done = self.step_idx >= self.spec.max_steps;
        (reward, done)
    }
}

/// Roll out a pure-Rust `.bdpol.json` [`PolicyMlp`] natively on any [`Rig2D`] and return a [`Clip2D`].
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn rollout_rig2d_policy(
    rig: &Rig2D,
    policy: &PolicyMlp,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    seed: u64,
    end_effector: Option<LinkId>,
    targets: &[Vec2],
) -> Clip2D {
    let spec = RigRl2DSpec::from_rig(rig, end_effector);
    let mut env = RigRl2DEnv::new(spec.clone(), seed);
    let mut clip = Clip2D::new(name, duration, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    let mut obs_buf = vec![0.0f32; spec.obs_dim()];
    let mut obs_f64 = vec![0.0f64; spec.obs_dim()];
    let mut q_map: HashMap<JointId, f64> = HashMap::new();

    for fi in 0..n {
        if !targets.is_empty() {
            let seg = (fi * targets.len()) / n.max(1);
            env.target = targets[seg.min(targets.len() - 1)];
        }
        env.write_obs(&mut obs_buf);
        for (o64, &o32) in obs_f64.iter_mut().zip(obs_buf.iter()) {
            *o64 = o32 as f64;
        }
        let act_f64 = policy.infer(&obs_f64);
        let act_f32: Vec<f32> = act_f64.iter().map(|&v| v as f32).collect();
        let _ = env.step(&act_f32);

        q_map.clear();
        for (di, &jid) in spec.dof_joint_ids.iter().enumerate() {
            q_map.insert(JointId(jid), env.q[di]);
        }
        let poses = evaluate_fk_2d(rig, None, &q_map);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    let _ = JointKind2D::Fixed;
    clip
}

/// Splice an upstream procedural [`Clip2D`] into a live 2D RL policy via Bollo quintic inertialization.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn blend_rig2d_policy(
    rig: &Rig2D,
    upstream: &Clip2D,
    policy: &PolicyMlp,
    name: impl Into<String>,
    rl_duration: f64,
    blend_duration: f64,
    seed: u64,
    end_effector: Option<LinkId>,
    targets: &[Vec2],
) -> Clip2D {
    let rl_clip = rollout_rig2d_policy(
        rig,
        policy,
        "rl_segment",
        rl_duration,
        upstream.fps,
        seed,
        end_effector,
        targets,
    );
    transition_inertial_quintic_2d(upstream, &rl_clip, name, blend_duration)
}
