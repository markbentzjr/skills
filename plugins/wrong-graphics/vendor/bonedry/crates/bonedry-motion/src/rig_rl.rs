//! Pure-Rust generic articulated-rig RL environment, C-ABI spec, and zero-dependency
//! `.bdpol.json` MLP rollout engine for **arbitrary** BoneDry rigs (Forma multi-part
//! assemblies, robot arms, quadrupeds, mechanisms).
//!
//! Compiles any `RigGraph` spanning tree into a compact, allocation-free `RigRlSpec`
//! with exact forward kinematics, 2nd-order velocity-controlled joint dynamics,
//! joint limits, and per-link / `UCX_*` sphere-tree obstacle clearance checking.

use crate::balance_rl::PolicyMlp;
use bonedry_core::{Clip, JointKind, LinkTrack, Quat, RigGraph, Transform, TriMesh, Vec3};
use bonedry_solve::evaluate_fk_chain;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RigRlJointKind {
    Fixed,
    Hinge,
    Slider,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigRlLink {
    pub name: String,
    pub is_static: bool,
    pub rest_pos: [f64; 3],
    pub rest_rot: [f64; 4],
    pub mass: f64,
    /// Bounding spheres `(center_local, radius)` extracted from `UCX_*` collision hulls or visual mesh.
    pub col_spheres: Vec<([f64; 3], f64)>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigRlJoint {
    pub joint_idx: usize,
    pub name: String,
    pub parent: usize,
    pub child: usize,
    pub kind: RigRlJointKind,
    pub anchor_parent: [f64; 3],
    pub anchor_child: [f64; 3],
    pub axis_parent: [f64; 3],
    pub rest_rel_rot: [f64; 4],
    pub dof_index: Option<usize>,
    pub lo: f64,
    pub hi: f64,
    pub damping: f64,
    pub max_vel: f64,
    pub max_acc: f64,
}

/// Portable, serializable specification of any BoneDry `RigGraph` as a vectorized RL environment.
/// Embedded inside `.puffer.py` exports and passed directly to `bonedry_puffer_rig_new`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigRlSpec {
    pub rig_name: String,
    pub task: String,
    pub dt: f64,
    pub max_steps: usize,
    pub root_link: usize,
    pub ee_link: usize,
    pub ee_tip_local: [f64; 3],
    pub links: Vec<RigRlLink>,
    pub tree_joints: Vec<RigRlJoint>,
    pub actuated_joints: Vec<String>,
    pub obstacle_links: Vec<usize>,
    pub collision_pairs: Vec<(usize, usize)>,
}

impl RigRlSpec {
    pub fn dof_count(&self) -> usize {
        self.actuated_joints.len()
    }

    pub fn obs_dim(&self) -> usize {
        self.dof_count() * 2 + 7
    }

    pub fn act_dim(&self) -> usize {
        self.dof_count()
    }

    pub fn to_json_string(&self) -> Result<String, String> {
        serde_json::to_string(self).map_err(|e| format!("failed to serialize RigRlSpec: {e}"))
    }

    pub fn from_json_str(s: &str) -> Result<Self, String> {
        serde_json::from_str(s).map_err(|e| format!("failed to parse RigRlSpec JSON: {e}"))
    }

    /// Compile any BoneDry `RigGraph` into a fast, serializable `RigRlSpec`.
    pub fn from_rig(
        rig: &RigGraph,
        end_effector: Option<&str>,
        task: Option<&str>,
    ) -> Result<Self, String> {
        if rig.links.is_empty() {
            return Err("RigRlSpec::from_rig: rig has no links".into());
        }

        let (tree_ids, _) = rig.partition_spanning_tree();
        // Topologically sort tree joints from root so FK is a single linear pass.
        let mut visited = vec![false; rig.links.len()];
        let mut depth = vec![0usize; rig.links.len()];
        let mut parent_joint_of: Vec<Option<usize>> = vec![None; rig.links.len()];
        visited[rig.root.0] = true;

        let mut ordered_jids = Vec::with_capacity(tree_ids.len());
        let mut remaining = tree_ids;
        loop {
            let mut progressed = false;
            let mut next_rem = Vec::new();
            for jid in remaining {
                let j = &rig.joints[jid.0];
                if visited[j.parent.0] && !visited[j.child.0] {
                    visited[j.child.0] = true;
                    depth[j.child.0] = depth[j.parent.0] + 1;
                    parent_joint_of[j.child.0] = Some(jid.0);
                    ordered_jids.push(jid);
                    progressed = true;
                } else if !visited[j.child.0] {
                    next_rem.push(jid);
                }
            }
            if !progressed || next_rem.is_empty() {
                break;
            }
            remaining = next_rem;
        }

        let mut tree_joints = Vec::with_capacity(ordered_jids.len());
        let mut actuated_joints = Vec::new();
        let mut actuated_link_set: HashSet<usize> = HashSet::new();

        for jid in ordered_jids {
            let j = &rig.joints[jid.0];
            let (kind, lo, hi, max_vel, max_acc) = match j.kind {
                JointKind::Fixed => (RigRlJointKind::Fixed, 0.0, 0.0, 0.0, 0.0),
                JointKind::Hinge { range, .. } => {
                    let (lo, hi) = range.unwrap_or((-PI, PI));
                    (RigRlJointKind::Hinge, lo, hi, 2.6, 14.0)
                }
                JointKind::Slider { range, .. } => {
                    let (lo, hi) = range.unwrap_or((-0.35, 0.35));
                    (RigRlJointKind::Slider, lo, hi, 0.8, 6.0)
                }
                JointKind::Ball { swing_limit, .. } => {
                    let lim = swing_limit.unwrap_or(PI * 0.6);
                    (RigRlJointKind::Hinge, -lim, lim, 2.6, 14.0)
                }
            };
            let dof_index = if kind != RigRlJointKind::Fixed {
                let idx = actuated_joints.len();
                actuated_joints.push(j.name.clone());
                actuated_link_set.insert(j.child.0);
                Some(idx)
            } else {
                None
            };
            tree_joints.push(RigRlJoint {
                joint_idx: jid.0,
                name: j.name.clone(),
                parent: j.parent.0,
                child: j.child.0,
                kind,
                anchor_parent: j.anchor_parent.to_array(),
                anchor_child: j.anchor_child.to_array(),
                axis_parent: j.axis_parent.normalize_or_zero().to_array(),
                rest_rel_rot: [
                    j.rest_rel_rot.x,
                    j.rest_rel_rot.y,
                    j.rest_rel_rot.z,
                    j.rest_rel_rot.w,
                ],
                dof_index,
                lo,
                hi,
                damping: j.damping.max(0.05),
                max_vel,
                max_acc,
            });
        }

        if actuated_joints.is_empty() {
            return Err(format!(
                "RigRlSpec::from_rig: rig '{}' has no actuated Hinge/Slider joints",
                rig.name
            ));
        }

        // Propagate actuated ancestry so fixed tool attachments on moving chains count as moving.
        let mut is_moving = vec![false; rig.links.len()];
        for tj in &tree_joints {
            if tj.dof_index.is_some() || is_moving[tj.parent] {
                is_moving[tj.child] = true;
            }
        }

        // Select end-effector link: explicit name or deepest moving leaf link.
        let ee_link = if let Some(ee_name) = end_effector {
            rig.link_id(ee_name)
                .map(|id| id.0)
                .ok_or_else(|| format!("end_effector link '{}' not found in rig", ee_name))?
        } else {
            let mut best = rig.root.0;
            let mut best_depth = 0usize;
            for (idx, &d) in depth.iter().enumerate() {
                if is_moving[idx] && d >= best_depth {
                    best = idx;
                    best_depth = d;
                }
            }
            best
        };

        // Compute end-effector tip in `ee_link` local frame (farthest AABB face from its parent joint anchor).
        let ee_tip_local = compute_ee_tip_local(rig, ee_link, parent_joint_of[ee_link]);

        // Extract compact collision spheres per link from UCX_* hulls (preferred) or visual mesh.
        let mut links = Vec::with_capacity(rig.links.len());
        for link in &rig.links {
            let spheres = if !link.collision_hulls.is_empty() {
                let mut all = Vec::new();
                for h in &link.collision_hulls {
                    all.extend(spheres_for_mesh(h, 2));
                }
                all
            } else if let Some(ref m) = link.mesh {
                spheres_for_mesh(m, 3)
            } else {
                vec![([0.0, 0.0, 0.0], 0.03)]
            };
            links.push(RigRlLink {
                name: link.name.clone(),
                is_static: link.is_static || !is_moving[link.id.0],
                rest_pos: link.rest_world.pos.to_array(),
                rest_rot: [
                    link.rest_world.rot.x,
                    link.rest_world.rot.y,
                    link.rest_world.rot.z,
                    link.rest_world.rot.w,
                ],
                mass: link.inertial.mass.max(0.05),
                col_spheres: spheres,
            });
        }

        // Static non-root links act as scene obstacles (e.g., Forma obstacle pillars / fixtures).
        let mut obstacle_links = Vec::new();
        for (i, l) in links.iter().enumerate() {
            if i != rig.root.0 && l.is_static {
                obstacle_links.push(i);
            }
        }

        // Build collision pairs between moving links and obstacle links (respecting contact_excludes).
        let excluded: HashSet<(usize, usize)> = rig
            .contact_excludes
            .iter()
            .flat_map(|&(a, b)| [(a.0, b.0), (b.0, a.0)])
            .collect();
        let mut collision_pairs = Vec::new();
        for (m_idx, &moving) in is_moving.iter().enumerate() {
            if !moving {
                continue;
            }
            for &obs_idx in &obstacle_links {
                if !excluded.contains(&(m_idx, obs_idx)) {
                    collision_pairs.push((m_idx, obs_idx));
                }
            }
        }

        Ok(Self {
            rig_name: rig.name.clone(),
            task: task.unwrap_or("reach").to_string(),
            dt: 1.0 / 60.0,
            max_steps: 180,
            root_link: rig.root.0,
            ee_link,
            ee_tip_local: ee_tip_local.to_array(),
            links,
            tree_joints,
            actuated_joints,
            obstacle_links,
            collision_pairs,
        })
    }
}

fn compute_ee_tip_local(rig: &RigGraph, ee_link: usize, parent_jid: Option<usize>) -> Vec3 {
    let link = &rig.links[ee_link];
    let anchor = parent_jid
        .map(|jid| rig.joints[jid].anchor_child)
        .unwrap_or(Vec3::ZERO);
    let Some(ref mesh) = link.mesh else {
        return Vec3::ZERO;
    };
    if mesh.positions.is_empty() {
        return Vec3::ZERO;
    }
    let aabb = mesh.aabb();
    let center = aabb.center();
    let dir = center - anchor;
    let ext = aabb.max - aabb.min;
    if dir.length() > 1e-4 {
        let u = dir.normalize_or_zero();
        // Project half-extents along direction from parent anchor toward tool tip.
        let reach = 0.45 * (ext.x * u.x.abs() + ext.y * u.y.abs() + ext.z * u.z.abs());
        center + u * reach
    } else {
        center
    }
}

fn spheres_for_mesh(mesh: &TriMesh, max_spheres: usize) -> Vec<([f64; 3], f64)> {
    if mesh.positions.is_empty() {
        return vec![([0.0, 0.0, 0.0], 0.02)];
    }
    let aabb = mesh.aabb();
    let size = aabb.max - aabb.min;
    let c = aabb.center();
    let dims = [size.x, size.y, size.z];
    let mut order = [0usize, 1, 2];
    order.sort_by(|&a, &b| dims[b].partial_cmp(&dims[a]).unwrap_or(std::cmp::Ordering::Equal));
    let longest = dims[order[0]];
    let cross = (dims[order[1]].hypot(dims[order[2]]) * 0.5).max(0.012);

    let n = if longest > cross * 2.4 && max_spheres >= 3 {
        3
    } else if longest > cross * 1.4 && max_spheres >= 2 {
        2
    } else {
        1
    };

    if n == 1 {
        let r = (size.length() * 0.42).max(0.012);
        return vec![(c.to_array(), r)];
    }

    let r = (cross * 0.88).max(0.015);
    let span = (longest - 2.0 * r).max(0.0);
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let frac = if n == 1 {
            0.0
        } else {
            (i as f64 / (n - 1) as f64) - 0.5
        };
        let mut p = c.to_array();
        p[order[0]] += frac * span;
        out.push((p, r));
    }
    out
}

/// Deterministic xorshift64* PRNG (identical style to `balance_rl.rs`).
#[derive(Debug, Clone)]
struct Rng {
    state: u64,
}

impl Rng {
    fn new(seed: u64) -> Self {
        Self {
            state: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15).max(1),
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        let u = (self.next_u64() >> 11) as f64 * (1.0 / ((1u64 << 53) as f64));
        lo + (hi - lo) * u
    }
}

/// Single vectorized instance of the pure-Rust generic articulated rig RL environment.
#[derive(Debug, Clone)]
pub struct RigRlEnv {
    pub spec: RigRlSpec,
    pub q: Vec<f64>,
    pub dq: Vec<f64>,
    pub prev_act: Vec<f64>,
    pub target: Vec3,
    pub track_center: Vec3,
    pub track_phase: f64,
    pub world_tfs: Vec<Transform>,
    pub ee_pos: Vec3,
    pub prev_dist: f64,
    pub min_clearance: f64,
    pub step_idx: usize,
    pub success_steps: usize,
    pub collision_steps: usize,
    pub reached: bool,
    rng: Rng,
}

impl RigRlEnv {
    pub fn new(spec: RigRlSpec, seed: u64) -> Self {
        let d = spec.dof_count();
        let n_links = spec.links.len();
        let mut env = Self {
            spec,
            q: vec![0.0; d],
            dq: vec![0.0; d],
            prev_act: vec![0.0; d],
            target: Vec3::ZERO,
            track_center: Vec3::ZERO,
            track_phase: 0.0,
            world_tfs: vec![Transform::IDENTITY; n_links],
            ee_pos: Vec3::ZERO,
            prev_dist: 0.0,
            min_clearance: 1.0,
            step_idx: 0,
            success_steps: 0,
            collision_steps: 0,
            reached: false,
            rng: Rng::new(seed),
        };
        env.reset(seed, None, None, None);
        env
    }

    pub fn eval_fk_into(&self, q_vals: &[f64], out: &mut [Transform]) {
        for (i, l) in self.spec.links.iter().enumerate() {
            out[i] = Transform {
                pos: Vec3::from_array(l.rest_pos),
                rot: Quat::from_xyzw(l.rest_rot[0], l.rest_rot[1], l.rest_rot[2], l.rest_rot[3])
                    .normalize(),
                scale: Vec3::ONE,
            };
        }
        for tj in &self.spec.tree_joints {
            let p_tf = out[tj.parent];
            let anchor_world = p_tf.transform_point(Vec3::from_array(tj.anchor_parent));
            let axis_world = p_tf
                .transform_dir(Vec3::from_array(tj.axis_parent))
                .normalize_or_zero();
            let rest_rel = Quat::from_xyzw(
                tj.rest_rel_rot[0],
                tj.rest_rel_rot[1],
                tj.rest_rel_rot[2],
                tj.rest_rel_rot[3],
            )
            .normalize();
            let base_child_rot = p_tf.rot.mul(rest_rel).normalize();
            let qv = tj.dof_index.map(|d| q_vals[d]).unwrap_or(0.0);
            let (child_rot, disp_world) = match tj.kind {
                RigRlJointKind::Fixed => (base_child_rot, Vec3::ZERO),
                RigRlJointKind::Hinge => (
                    Quat::from_axis_angle(axis_world, qv)
                        .mul(base_child_rot)
                        .normalize(),
                    Vec3::ZERO,
                ),
                RigRlJointKind::Slider => (base_child_rot, axis_world * qv),
            };
            let child_pos =
                anchor_world + disp_world - child_rot.rotate_vec3(Vec3::from_array(tj.anchor_child));
            out[tj.child] = Transform {
                pos: child_pos,
                rot: child_rot,
                scale: Vec3::ONE,
            };
        }
    }

    fn compute_min_clearance(&self, tfs: &[Transform]) -> f64 {
        if self.spec.collision_pairs.is_empty() {
            return 1.0;
        }
        let mut best = 1.0f64;
        for &(a_idx, b_idx) in &self.spec.collision_pairs {
            let ta = tfs[a_idx];
            let tb = tfs[b_idx];
            let la = &self.spec.links[a_idx];
            let lb = &self.spec.links[b_idx];
            for &(ca, ra) in &la.col_spheres {
                let pa = ta.transform_point(Vec3::from_array(ca));
                for &(cb, rb) in &lb.col_spheres {
                    let pb = tb.transform_point(Vec3::from_array(cb));
                    let clear = (pa - pb).length() - (ra + rb);
                    if clear < best {
                        best = clear;
                    }
                }
            }
        }
        best
    }

    /// Sample a guaranteed-reachable, obstacle-free 3D workspace target by forward-sampling valid `q`.
    pub fn sample_reachable_target(&mut self) -> Vec3 {
        let d = self.spec.dof_count();
        let mut q_sample = vec![0.0; d];
        let mut tfs = vec![Transform::IDENTITY; self.spec.links.len()];
        let tip_local = Vec3::from_array(self.spec.ee_tip_local);

        let mut fallback = self.ee_pos;
        for _ in 0..32 {
            for tj in &self.spec.tree_joints {
                if let Some(di) = tj.dof_index {
                    let margin = 0.12 * (tj.hi - tj.lo);
                    q_sample[di] = self.rng.uniform(tj.lo + margin, tj.hi - margin);
                }
            }
            self.eval_fk_into(&q_sample, &mut tfs);
            let ee = tfs[self.spec.ee_link].transform_point(tip_local);
            let clr = self.compute_min_clearance(&tfs);
            if ee.z > 0.06 && clr > 0.045 {
                if (ee - self.ee_pos).length() > 0.12 {
                    return ee;
                }
                fallback = ee;
            }
        }
        fallback
    }

    pub fn reset(
        &mut self,
        seed: u64,
        q_init: Option<&[f64]>,
        dq_init: Option<&[f64]>,
        fixed_target: Option<Vec3>,
    ) {
        self.rng = Rng::new(seed);
        let d = self.spec.dof_count();
        self.step_idx = 0;
        self.success_steps = 0;
        self.collision_steps = 0;
        self.reached = false;
        for i in 0..d {
            self.prev_act[i] = 0.0;
        }

        if let Some(qi) = q_init {
            for i in 0..d {
                self.q[i] = qi.get(i).copied().unwrap_or(0.0);
                self.dq[i] = dq_init.and_then(|v| v.get(i).copied()).unwrap_or(0.0);
            }
            // Clamp inside joint limits
            for tj in &self.spec.tree_joints {
                if let Some(di) = tj.dof_index {
                    self.q[di] = self.q[di].clamp(tj.lo, tj.hi);
                }
            }
        } else {
            // Mild randomized initial pose away from obstacles
            let mut tfs = vec![Transform::IDENTITY; self.spec.links.len()];
            for attempt in 0..16 {
                for tj in &self.spec.tree_joints {
                    if let Some(di) = tj.dof_index {
                        let span = (tj.hi - tj.lo) * 0.22;
                        let mid = 0.5 * (tj.lo + tj.hi);
                        self.q[di] = if attempt == 15 {
                            0.0f64.clamp(tj.lo, tj.hi)
                        } else {
                            self.rng.uniform(mid - span, mid + span).clamp(tj.lo, tj.hi)
                        };
                        self.dq[di] = 0.0;
                    }
                }
                self.eval_fk_into(&self.q, &mut tfs);
                if self.compute_min_clearance(&tfs) > 0.03 {
                    break;
                }
            }
        }

        let q_clone = self.q.clone();
        let mut tfs = std::mem::take(&mut self.world_tfs);
        self.eval_fk_into(&q_clone, &mut tfs);
        self.world_tfs = tfs;
        let tip_local = Vec3::from_array(self.spec.ee_tip_local);
        self.ee_pos = self.world_tfs[self.spec.ee_link].transform_point(tip_local);
        self.min_clearance = self.compute_min_clearance(&self.world_tfs);

        self.target = fixed_target.unwrap_or_else(|| self.sample_reachable_target());
        self.track_center = self.target;
        self.track_phase = self.rng.uniform(0.0, 2.0 * PI);
        self.prev_dist = (self.target - self.ee_pos).length();
    }

    pub fn observe_into(&self, out: &mut [f64]) {
        let d = self.spec.dof_count();
        debug_assert!(out.len() >= d * 2 + 7);
        for tj in &self.spec.tree_joints {
            if let Some(di) = tj.dof_index {
                let mid = 0.5 * (tj.lo + tj.hi);
                let half = (0.5 * (tj.hi - tj.lo)).max(1e-4);
                out[di] = ((self.q[di] - mid) / half).clamp(-1.5, 1.5);
                out[d + di] = (self.dq[di] / tj.max_vel.max(0.1)).clamp(-2.0, 2.0);
            }
        }
        let err = self.target - self.ee_pos;
        let base = 2 * d;
        out[base] = self.ee_pos.x;
        out[base + 1] = self.ee_pos.y;
        out[base + 2] = self.ee_pos.z;
        out[base + 3] = err.x;
        out[base + 4] = err.y;
        out[base + 5] = err.z;
        out[base + 6] = self.min_clearance.clamp(-0.2, 1.0);
    }

    pub fn observe(&self) -> Vec<f64> {
        let mut o = vec![0.0; self.spec.obs_dim()];
        self.observe_into(&mut o);
        o
    }

    pub fn step(&mut self, actions: &[f64]) -> (f64, bool) {
        let d = self.spec.dof_count();
        let dt_sub = self.spec.dt * 0.5;
        let mut act_sq = 0.0;
        let mut dact_sq = 0.0;

        for _sub in 0..2 {
            for tj in &self.spec.tree_joints {
                let Some(di) = tj.dof_index else { continue };
                let a = actions.get(di).copied().unwrap_or(0.0).clamp(-1.0, 1.0);
                let v_cmd = a * tj.max_vel;
                let kp_v = 12.0;
                let raw_acc = kp_v * (v_cmd - self.dq[di]) - tj.damping * 0.6 * self.dq[di];
                let acc = raw_acc.clamp(-tj.max_acc, tj.max_acc);
                self.dq[di] = (self.dq[di] + acc * dt_sub).clamp(-tj.max_vel * 1.15, tj.max_vel * 1.15);
                self.q[di] += self.dq[di] * dt_sub;
                if self.q[di] < tj.lo {
                    self.q[di] = tj.lo;
                    if self.dq[di] < 0.0 {
                        self.dq[di] = 0.0;
                    }
                } else if self.q[di] > tj.hi {
                    self.q[di] = tj.hi;
                    if self.dq[di] > 0.0 {
                        self.dq[di] = 0.0;
                    }
                }
            }
        }

        for di in 0..d {
            let a = actions.get(di).copied().unwrap_or(0.0).clamp(-1.0, 1.0);
            act_sq += a * a;
            let da = a - self.prev_act[di];
            dact_sq += da * da;
            self.prev_act[di] = a;
        }
        let inv_d = 1.0 / (d.max(1) as f64);

        // Optional moving target for `track` task
        if self.spec.task == "track" {
            let t = self.step_idx as f64 * self.spec.dt;
            let w = 1.4;
            self.target = self.track_center
                + Vec3::new(
                    0.07 * (w * t + self.track_phase).cos(),
                    0.09 * (w * t + self.track_phase).sin(),
                    0.05 * (2.0 * w * t + self.track_phase).sin(),
                );
        }

        let q_clone = self.q.clone();
        let mut tfs = std::mem::take(&mut self.world_tfs);
        self.eval_fk_into(&q_clone, &mut tfs);
        self.world_tfs = tfs;
        let tip_local = Vec3::from_array(self.spec.ee_tip_local);
        self.ee_pos = self.world_tfs[self.spec.ee_link].transform_point(tip_local);
        self.min_clearance = self.compute_min_clearance(&self.world_tfs);

        let dist = (self.target - self.ee_pos).length();
        let progress = self.prev_dist - dist;
        self.prev_dist = dist;

        let dq_norm: f64 = self.dq.iter().map(|v| v * v).sum::<f64>().sqrt();

        let mut rew = -2.4 * dist + 2.4 * (-8.5 * dist).exp() + 8.0 * progress;
        if dist < 0.045 {
            rew += 2.6;
            self.success_steps += 1;
            if dist < 0.025 && dq_norm < 0.30 {
                rew += 1.8;
            }
            if self.min_clearance > 0.0 {
                self.reached = true;
            }
        }
        // Smooth obstacle clearance margin + strong penetration penalty
        if self.min_clearance < 0.045 {
            let pen = ((0.045 - self.min_clearance) / 0.045).min(4.0);
            rew -= 6.5 * pen;
            if self.min_clearance < 0.0 {
                self.collision_steps += 1;
                rew -= 12.0;
            }
        }
        rew -= 0.012 * act_sq * inv_d + 0.014 * dact_sq * inv_d;

        self.step_idx += 1;
        let done = self.step_idx >= self.spec.max_steps;
        (rew, done)
    }
}

/// Extract current joint positions `q` and joint velocities `dq` for all actuated joints of `rig`
/// at timestamp `t` of an existing `Clip` (for seamless warm-start handoff into `policy_blend`).
pub fn extract_joint_state_from_clip(
    rig: &RigGraph,
    spec: &RigRlSpec,
    clip: &Clip,
    t: f64,
) -> (Vec<f64>, Vec<f64>) {
    let dt = (1.0 / clip.fps.max(30.0)).min(0.02);
    let q_now = sample_q_at(rig, spec, clip, t);
    let q_prev = sample_q_at(rig, spec, clip, (t - dt).max(0.0));
    let dq = if t > 1e-6 {
        q_now
            .iter()
            .zip(q_prev.iter())
            .map(|(a, b)| (a - b) / dt)
            .collect()
    } else {
        vec![0.0; spec.dof_count()]
    };
    (q_now, dq)
}

fn sample_q_at(rig: &RigGraph, spec: &RigRlSpec, clip: &Clip, t: f64) -> Vec<f64> {
    let mut q = vec![0.0; spec.dof_count()];
    for tj in &spec.tree_joints {
        let Some(di) = tj.dof_index else { continue };
        let j = &rig.joints[tj.joint_idx];
        let p_tf = clip
            .sample_link_pose(j.parent, t)
            .unwrap_or(rig.links[j.parent.0].rest_world);
        let c_tf = clip
            .sample_link_pose(j.child, t)
            .unwrap_or(rig.links[j.child.0].rest_world);
        let val = match tj.kind {
            RigRlJointKind::Hinge => {
                let axis_w = p_tf.transform_dir(j.axis_parent).normalize_or_zero();
                let base_rot = p_tf.rot.mul(j.rest_rel_rot).normalize();
                let q_delta = c_tf.rot.mul(base_rot.conjugate()).normalize();
                let rot_vec = q_delta.log_so3();
                rot_vec.dot(axis_w).clamp(tj.lo, tj.hi)
            }
            RigRlJointKind::Slider => {
                let axis_w = p_tf.transform_dir(j.axis_parent).normalize_or_zero();
                let anchor_p = p_tf.transform_point(j.anchor_parent);
                let anchor_c = c_tf.transform_point(j.anchor_child);
                (anchor_c - anchor_p).dot(axis_w).clamp(tj.lo, tj.hi)
            }
            RigRlJointKind::Fixed => 0.0,
        };
        q[di] = val;
    }
    q
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigFrameTelemetry {
    pub time_s: f64,
    pub ee_pos: [f64; 3],
    pub target_pos: [f64; 3],
    pub err_m: f64,
    pub min_clearance_m: f64,
    pub waypoint_idx: usize,
    pub reached_count: usize,
    pub collisions: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigEpisodeTelemetry {
    pub label: String,
    pub seed: u64,
    pub rig_name: String,
    pub end_effector: String,
    pub frames: Vec<RigFrameTelemetry>,
    pub waypoints: Vec<[f64; 3]>,
    pub waypoints_reached: usize,
    pub min_clearance_overall_m: f64,
    pub final_err_m: f64,
    pub collisions: usize,
    pub duration_s: f64,
    pub blend_time_s: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct RigRolloutConfig {
    pub label: String,
    pub seed: u64,
    pub duration: f64,
    pub fps: f64,
    pub end_effector: Option<String>,
    pub task: Option<String>,
    pub waypoints: Vec<Vec3>,
    pub q_init: Option<Vec<f64>>,
    pub dq_init: Option<Vec<f64>>,
}

impl Default for RigRolloutConfig {
    fn default() -> Self {
        Self {
            label: "Rig RL Reach".into(),
            seed: 42,
            duration: 4.0,
            fps: 30.0,
            end_effector: None,
            task: None,
            waypoints: Vec::new(),
            q_init: None,
            dq_init: None,
        }
    }
}

/// Execute a trained `.bdpol.json` policy natively in pure Rust on **any** BoneDry `RigGraph`,
/// returning a full FK-sampled `Clip` (compatible with Forma/Hullyeah/Jolteon/USD/UE5/Godot/Unity)
/// and structured `RigEpisodeTelemetry`.
pub fn rollout_rig_policy(
    rig: &RigGraph,
    policy: &PolicyMlp,
    cfg: &RigRolloutConfig,
) -> Result<(Clip, RigEpisodeTelemetry), String> {
    let ee_opt = cfg.end_effector.as_deref().or_else(|| {
        if policy.metadata.end_effector.is_empty() {
            None
        } else {
            Some(policy.metadata.end_effector.as_str())
        }
    });
    let task_opt = cfg.task.as_deref().or_else(|| {
        if policy.metadata.task.is_empty() {
            None
        } else {
            Some(policy.metadata.task.as_str())
        }
    });
    let spec = RigRlSpec::from_rig(rig, ee_opt, task_opt)?;

    if policy.obs_dim != spec.obs_dim() || policy.act_dim != spec.act_dim() {
        return Err(format!(
            "policy dimensions (obs={}, act={}) do not match rig '{}' (obs={}, act={} for {} DOFs)",
            policy.obs_dim,
            policy.act_dim,
            rig.name,
            spec.obs_dim(),
            spec.act_dim(),
            spec.dof_count()
        ));
    }

    let mut env = RigRlEnv::new(spec.clone(), cfg.seed);
    let waypoints: Vec<Vec3> = if !cfg.waypoints.is_empty() {
        cfg.waypoints.clone()
    } else {
        // Generate 3 diverse reachable waypoints around the rig's workspace
        let mut wps = Vec::with_capacity(3);
        let mut wp_env = RigRlEnv::new(spec.clone(), cfg.seed.wrapping_add(1337));
        for _ in 0..3 {
            let wp = wp_env.sample_reachable_target();
            wp_env.ee_pos = wp;
            wps.push(wp);
        }
        wps
    };

    env.reset(
        cfg.seed,
        cfg.q_init.as_deref(),
        cfg.dq_init.as_deref(),
        Some(waypoints[0]),
    );

    let fps = cfg.fps.max(10.0);
    let duration = cfg.duration.max(0.5);
    let n_frames = (duration * fps).round().max(2.0) as usize + 1;
    let sim_dt = spec.dt;
    let sub_per_frame = ((1.0 / fps) / sim_dt).round().max(1.0) as usize;

    let mut clip = Clip::new(&cfg.label, duration, fps, false);
    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(n_frames),
            rotations: Vec::with_capacity(n_frames),
            scales: Vec::with_capacity(n_frames),
        })
        .collect();

    let mut frames_tel = Vec::with_capacity(n_frames);
    let mut full_jvals = vec![0.0; rig.joints.len()];
    let mut wp_idx = 0usize;
    let mut wp_dwell = 0usize;
    let mut reached_count = 0usize;
    let mut min_clr_all = f64::INFINITY;
    let mut total_collisions = 0usize;
    let max_steps_per_wp = ((n_frames * sub_per_frame) / waypoints.len().max(1)).max(30);
    let mut steps_on_wp = 0usize;

    for f in 0..n_frames {
        let t_s = f as f64 / fps;

        if f > 0 {
            for _ in 0..sub_per_frame {
                let obs = env.observe();
                let act = policy.infer(&obs);
                let (_r, _done) = env.step(&act);
                steps_on_wp += 1;
                if env.min_clearance < 0.0 {
                    total_collisions += 1;
                }
                let err = (env.target - env.ee_pos).length();
                if err < 0.045 {
                    wp_dwell += 1;
                } else {
                    wp_dwell = 0;
                }
                let ready_advance = wp_dwell >= 8 || steps_on_wp >= max_steps_per_wp;
                if ready_advance && wp_idx + 1 < waypoints.len() {
                    if err < 0.055 {
                        reached_count += 1;
                    }
                    wp_idx += 1;
                    wp_dwell = 0;
                    steps_on_wp = 0;
                    env.target = waypoints[wp_idx];
                    env.prev_dist = (env.target - env.ee_pos).length();
                }
            }
        }

        // Write exact BoneDry FK poses for all rig links
        for tj in &spec.tree_joints {
            if let Some(di) = tj.dof_index {
                full_jvals[tj.joint_idx] = env.q[di];
            }
        }
        let world_tfs = evaluate_fk_chain(rig, &full_jvals);
        for (i, tf) in world_tfs.iter().enumerate() {
            let rot = if let Some(&prev) = tracks[i].rotations.last() {
                tf.rot.align_hemisphere(prev)
            } else {
                tf.rot
            };
            tracks[i].positions.push(tf.pos);
            tracks[i].rotations.push(rot);
            tracks[i].scales.push(tf.scale);
        }

        let err_m = (env.target - env.ee_pos).length();
        if env.min_clearance < min_clr_all {
            min_clr_all = env.min_clearance;
        }
        frames_tel.push(RigFrameTelemetry {
            time_s: t_s,
            ee_pos: env.ee_pos.to_array(),
            target_pos: env.target.to_array(),
            err_m,
            min_clearance_m: env.min_clearance,
            waypoint_idx: wp_idx,
            reached_count,
            collisions: total_collisions,
        });
    }

    let final_err_m = frames_tel.last().map(|f| f.err_m).unwrap_or(0.0);
    if final_err_m < 0.055 && reached_count < waypoints.len() {
        reached_count += 1;
    }

    clip.times = (0..n_frames).map(|i| i as f64 / fps).collect();
    clip.duration = (n_frames.saturating_sub(1)) as f64 / fps;
    clip.link_tracks = tracks;

    let tel = RigEpisodeTelemetry {
        label: cfg.label.clone(),
        seed: cfg.seed,
        rig_name: rig.name.clone(),
        end_effector: spec.links[spec.ee_link].name.clone(),
        frames: frames_tel,
        waypoints: waypoints.iter().map(|w| w.to_array()).collect(),
        waypoints_reached: reached_count,
        min_clearance_overall_m: if min_clr_all.is_finite() { min_clr_all } else { 1.0 },
        final_err_m,
        collisions: total_collisions,
        duration_s: clip.duration,
        blend_time_s: None,
    };

    Ok((clip, tel))
}

#[cfg(test)]
mod tests {
    use super::*;
    use bonedry_bind::{bind_rigid_assembly, PartInput};
    use std::sync::Arc;

    #[test]
    fn generic_rig_rl_env_compiles_and_steps_any_arm() {
        let parts = vec![
            PartInput {
                name: "base".into(),
                mesh: Arc::new(TriMesh::make_box("base", 0.24, 0.24, 0.08)),
                rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.04)),
                tags: vec![],
            },
            PartInput {
                name: "upper".into(),
                mesh: Arc::new(TriMesh::make_box("upper", 0.06, 0.06, 0.28)),
                rest_world: Transform::from_pos(Vec3::new(0.0, 0.0, 0.22)),
                tags: vec![],
            },
            PartInput {
                name: "forearm".into(),
                mesh: Arc::new(TriMesh::make_box("forearm", 0.24, 0.05, 0.05)),
                rest_world: Transform::from_pos(Vec3::new(0.12, 0.0, 0.36)),
                tags: vec![],
            },
            PartInput {
                name: "pillar".into(),
                mesh: Arc::new(TriMesh::make_box("pillar", 0.08, 0.08, 0.34)),
                rest_world: Transform::from_pos(Vec3::new(0.18, 0.16, 0.17)),
                tags: vec![],
            },
        ];
        let mut rig = bind_rigid_assembly("test_arm", &parts, Some("base"), 2700.0).unwrap();
        let base = rig.link_id("base").unwrap();
        let upper = rig.link_id("upper").unwrap();
        let forearm = rig.link_id("forearm").unwrap();
        let pillar = rig.link_id("pillar").unwrap();
        rig.add_joint_world("j1", base, upper, JointKind::Hinge { axis: Vec3::Z, range: Some((-2.5, 2.5)) }, Vec3::new(0.0, 0.0, 0.08), Vec3::Z, 0.2);
        rig.add_joint_world("j2", upper, forearm, JointKind::Hinge { axis: Vec3::Y, range: Some((-1.8, 1.8)) }, Vec3::new(0.0, 0.0, 0.36), Vec3::Y, 0.2);
        rig.add_joint_world("j_obs", base, pillar, JointKind::Fixed, Vec3::new(0.18, 0.16, 0.04), Vec3::Z, 0.2);

        let spec = RigRlSpec::from_rig(&rig, Some("forearm"), Some("reach")).unwrap();
        assert_eq!(spec.dof_count(), 2);
        assert_eq!(spec.obs_dim(), 11);
        assert_eq!(spec.act_dim(), 2);
        assert_eq!(spec.obstacle_links.len(), 1);
        assert!(!spec.collision_pairs.is_empty());

        let json = spec.to_json_string().unwrap();
        let rt = RigRlSpec::from_json_str(&json).unwrap();
        let mut env = RigRlEnv::new(rt, 42);
        let obs0 = env.observe();
        assert_eq!(obs0.len(), 11);
        let (r, done) = env.step(&[0.5, -0.3]);
        assert!(r.is_finite());
        assert!(!done);
    }
}
