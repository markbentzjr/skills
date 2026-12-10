use crate::collision::{ColliderSet, CollisionScratch, ContactPair};
use bonedry_core::{
    EqualityConstraint, JointId, JointKind, LinkId, Quat, RigGraph, Transform, Vec3,
};
use std::collections::HashMap;
use std::f64::consts::PI;

#[derive(Debug, Clone)]
pub struct XpbdConfig {
    pub substeps: usize,
    pub iterations_per_substep: usize,
    pub velocity_damping: f64,
    pub gravity: Vec3,
    /// Enable active unilateral GJK/EPA self-collision and penetration prevention inside XPBD.
    pub avoid_collisions: bool,
    /// Minimum surface safety clearance in meters when `avoid_collisions` is enabled (default 3 mm).
    pub collision_margin: f64,
    /// Contact constraint compliance (`0.0` = hard impenetrable rigid contact).
    pub contact_compliance: f64,
}

impl Default for XpbdConfig {
    fn default() -> Self {
        Self {
            substeps: 20,
            iterations_per_substep: 4,
            velocity_damping: 0.25,
            gravity: Vec3::ZERO,
            avoid_collisions: false,
            collision_margin: 0.003,
            contact_compliance: 0.0,
        }
    }
}

#[derive(Debug, Clone)]
pub enum JointDrive {
    /// Target joint angle in radians (hinge) or stroke in meters (slider).
    Position { target: f64, compliance: f64 },
}

#[derive(Debug, Clone, Default)]
pub struct XpbdStepReport {
    pub max_loop_residual_m: f64,
    pub max_joint_anchor_error_m: f64,
    pub joint_angles: Vec<f64>,
    pub joint_torques_nm: Vec<(JointId, f64)>,
    pub piston_strokes: Vec<(String, f64)>,
    pub active_contacts: usize,
    pub min_clearance_m: f64,
}

#[derive(Debug, Clone)]
struct XpbdBody {
    /// World CoM position.
    pos: Vec3,
    /// World principal-inertia orientation.
    quat: Quat,
    prev_pos: Vec3,
    prev_quat: Quat,
    vel: Vec3,
    omega: Vec3,
    inv_mass: f64,
    inv_inertia_local: Vec3,
    /// Transform from link origin frame to principal-axis CoM frame.
    link_to_com: Transform,
    /// Precomputed inverse `com_to_link = link_to_com^-1`.
    com_to_link: Transform,
}

impl XpbdBody {
    fn link_world_transform(&self) -> Transform {
        let com_world = Transform::from_pos_rot(self.pos, self.quat);
        com_world.compose(&self.com_to_link)
    }

    fn set_link_world_transform(&mut self, link_world: Transform) {
        let com_world = link_world.compose(&self.link_to_com);
        self.pos = com_world.pos;
        self.quat = com_world.rot.normalize();
        self.prev_pos = self.pos;
        self.prev_quat = self.quat;
    }

    /// Transform a point in link local coordinates into world space.
    #[inline]
    fn link_point_to_com_local(&self, p_link: Vec3) -> Vec3 {
        self.link_to_com.inverse_rigid().transform_point(p_link)
    }

    #[inline]
    fn link_dir_to_com_local(&self, d_link: Vec3) -> Vec3 {
        self.link_to_com.inverse_rigid().transform_dir(d_link).normalize_or_zero()
    }

    /// Compute `v^T * I_world^-1 * v` in diagonal principal-axis space (3-float multiply).
    #[inline]
    fn generalized_inv_inertia_scalar(&self, v_world: Vec3) -> f64 {
        if self.inv_mass == 0.0 {
            return 0.0;
        }
        let v_loc = self.quat.conjugate().rotate_vec3(v_world);
        v_loc.x * v_loc.x * self.inv_inertia_local.x
            + v_loc.y * v_loc.y * self.inv_inertia_local.y
            + v_loc.z * v_loc.z * self.inv_inertia_local.z
    }

    /// Apply world-space angular impulse `p` (`dq = I_world^-1 * p`).
    #[inline]
    fn apply_angular_impulse(&mut self, p_world: Vec3) {
        if self.inv_mass == 0.0 {
            return;
        }
        let p_loc = self.quat.conjugate().rotate_vec3(p_world);
        let dq_loc = p_loc.comp_mul(self.inv_inertia_local);
        let dq_world = self.quat.rotate_vec3(dq_loc);
        // Exact exponential step on SO(3), agrees with q + 0.5 [dq, 0] q to 1st order.
        self.quat = Quat::exp_so3(dq_world).mul(self.quat).normalize();
    }
}

#[derive(Debug, Clone)]
struct JointRuntime {
    r_parent_com: Vec3,
    r_child_com: Vec3,
    axis_parent_com: Vec3,
    axis_child_com: Vec3,
    ref_parent_com: Vec3,
    ref_child_com: Vec3,
    rest_rel_com: Quat,
    prev_wrapped_angle: f64,
    unwrapped_angle: f64,
    initial_angle: f64,
}

fn wrap_pi(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

/// Müller et al. (2020) rigid-body XPBD solver supporting open & closed-loop mechanisms,
/// hinges (limits + motors), sliders, ball joints, hydraulic pistons, and coupled gear ratios.
pub struct XpbdSolver {
    bodies: Vec<XpbdBody>,
    joint_rt: Vec<JointRuntime>,
    colliders: Option<ColliderSet>,
    col_scratch: Option<CollisionScratch>,
    pose_scratch: Vec<Transform>,
    pub config: XpbdConfig,
}

impl XpbdSolver {
    pub fn from_rig(rig: &RigGraph, config: XpbdConfig) -> Self {
        // Propagate static flag across `Fixed` joints anchored to a static parent so bolted
        // obstacles/fixtures behave as true infinite-mass rigid walls without elastic recoil.
        let mut eff_static: Vec<bool> = rig.links.iter().map(|l| l.is_static).collect();
        let mut changed = true;
        while changed {
            changed = false;
            for j in &rig.joints {
                if matches!(j.kind, JointKind::Fixed)
                    && eff_static[j.parent.0]
                    && !eff_static[j.child.0]
                {
                    eff_static[j.child.0] = true;
                    changed = true;
                }
            }
        }

        let mut bodies = Vec::with_capacity(rig.links.len());
        for (li, link) in rig.links.iter().enumerate() {
            let link_to_com =
                Transform::from_pos_rot(link.inertial.com_local, link.inertial.principal_quat);
            let com_to_link = link_to_com.inverse_rigid();
            let com_world = link.rest_world.compose(&link_to_com);
            let (inv_mass, inv_inertia_local) = if eff_static[li] || link.inertial.mass <= 1e-12 {
                (0.0, Vec3::ZERO)
            } else {
                let d = link.inertial.diag_inertia;
                (
                    1.0 / link.inertial.mass,
                    Vec3::new(
                        if d.x > 1e-15 { 1.0 / d.x } else { 0.0 },
                        if d.y > 1e-15 { 1.0 / d.y } else { 0.0 },
                        if d.z > 1e-15 { 1.0 / d.z } else { 0.0 },
                    ),
                )
            };
            bodies.push(XpbdBody {
                pos: com_world.pos,
                quat: com_world.rot.normalize(),
                prev_pos: com_world.pos,
                prev_quat: com_world.rot.normalize(),
                vel: Vec3::ZERO,
                omega: Vec3::ZERO,
                inv_mass,
                inv_inertia_local,
                link_to_com,
                com_to_link,
            });
        }

        let mut joint_rt = Vec::with_capacity(rig.joints.len());
        for j in &rig.joints {
            let bp = &bodies[j.parent.0];
            let bc = &bodies[j.child.0];
            let r_parent_com = bp.link_point_to_com_local(j.anchor_parent);
            let r_child_com = bc.link_point_to_com_local(j.anchor_child);
            let axis_parent_com = bp.link_dir_to_com_local(j.axis_parent);
            let axis_child_com = bc.link_dir_to_com_local(j.axis_child);
            let ref_parent_com = bp.link_dir_to_com_local(j.ref_parent);
            let ref_child_com = bc.link_dir_to_com_local(j.ref_child);
            let rest_rel_com = bp.quat.conjugate().mul(bc.quat).normalize();

            let mut rt = JointRuntime {
                r_parent_com,
                r_child_com,
                axis_parent_com,
                axis_child_com,
                ref_parent_com,
                ref_child_com,
                rest_rel_com,
                prev_wrapped_angle: 0.0,
                unwrapped_angle: 0.0,
                initial_angle: 0.0,
            };
            let init = Self::measure_hinge_wrapped_static(bp, bc, &rt);
            rt.prev_wrapped_angle = init;
            rt.unwrapped_angle = init;
            rt.initial_angle = init;
            joint_rt.push(rt);
        }

        let (colliders, col_scratch) = if config.avoid_collisions {
            let cs = ColliderSet::from_rig(rig);
            let sc = cs.make_scratch();
            (Some(cs), Some(sc))
        } else {
            (None, None)
        };
        let pose_scratch = vec![Transform::IDENTITY; bodies.len()];

        Self {
            bodies,
            joint_rt,
            colliders,
            col_scratch,
            pose_scratch,
            config,
        }
    }

    pub fn set_link_poses(&mut self, rig: &RigGraph, link_poses: &[Transform]) {
        for (i, tf) in link_poses.iter().enumerate() {
            if i < self.bodies.len() {
                self.bodies[i].set_link_world_transform(*tf);
                self.bodies[i].vel = Vec3::ZERO;
                self.bodies[i].omega = Vec3::ZERO;
            }
        }
        self.update_unwrapped_angles(rig);
    }

    pub fn link_world_transforms(&self) -> Vec<Transform> {
        self.bodies.iter().map(|b| b.link_world_transform()).collect()
    }

    pub fn joint_angle(&self, id: JointId) -> f64 {
        self.joint_rt[id.0].unwrapped_angle
    }

    fn measure_hinge_wrapped_static(bp: &XpbdBody, bc: &XpbdBody, rt: &JointRuntime) -> f64 {
        let a = bp.quat.rotate_vec3(rt.axis_parent_com).normalize_or_zero();
        let b1 = bp.quat.rotate_vec3(rt.ref_parent_com);
        let b1 = (b1 - a * b1.dot(a)).normalize_or_zero();
        let b2 = bc.quat.rotate_vec3(rt.ref_child_com);
        let b2 = (b2 - a * b2.dot(a)).normalize_or_zero();
        let sin_a = b1.cross(b2).dot(a);
        let cos_a = b1.dot(b2);
        sin_a.atan2(cos_a)
    }

    fn measure_slider_stroke_static(bp: &XpbdBody, bc: &XpbdBody, rt: &JointRuntime) -> f64 {
        let a = bp.quat.rotate_vec3(rt.axis_parent_com).normalize_or_zero();
        let p1 = bp.pos + bp.quat.rotate_vec3(rt.r_parent_com);
        let p2 = bc.pos + bc.quat.rotate_vec3(rt.r_child_com);
        (p2 - p1).dot(a)
    }

    fn update_unwrapped_angles(&mut self, rig: &RigGraph) {
        for j in &rig.joints {
            if matches!(j.kind, JointKind::Hinge { .. }) {
                let wrapped = Self::measure_hinge_wrapped_static(
                    &self.bodies[j.parent.0],
                    &self.bodies[j.child.0],
                    &self.joint_rt[j.id.0],
                );
                let rt = &mut self.joint_rt[j.id.0];
                let delta = wrap_pi(wrapped - rt.prev_wrapped_angle);
                rt.unwrapped_angle += delta;
                rt.prev_wrapped_angle = wrapped;
            }
        }
    }

    /// Müller (2020) unilateral non-penetration contact projection (`C >= 0`, `lambda >= 0`).
    /// Strictly pushes `link_a` along `-contact.normal` and `link_b` along `+contact.normal`
    /// with zero adhesion (never pulls separated links together).
    fn project_unilateral_contact(
        &mut self,
        contact: &ContactPair,
        margin: f64,
        compliance: f64,
        h: f64,
        lambda: &mut f64,
    ) {
        let pen = margin - contact.signed_dist;
        if pen <= 1e-9 || contact.link_a == contact.link_b {
            return;
        }
        let b1 = contact.link_a;
        let b2 = contact.link_b;
        let n_push_a = -contact.normal; // direction to push A away from B

        let r1_w = contact.point_a - self.bodies[b1.0].pos;
        let r2_w = contact.point_b - self.bodies[b2.0].pos;

        let r1xn = r1_w.cross(n_push_a);
        let r2xn = r2_w.cross(n_push_a);
        let w1 = self.bodies[b1.0].inv_mass + self.bodies[b1.0].generalized_inv_inertia_scalar(r1xn);
        let w2 = self.bodies[b2.0].inv_mass + self.bodies[b2.0].generalized_inv_inertia_scalar(r2xn);

        let alpha_tilde = compliance / (h * h);
        let denom = w1 + w2 + alpha_tilde;
        if denom < 1e-15 {
            return;
        }
        // Unilateral clamp: `lambda >= 0` guarantees strictly repulsive impulses
        let raw_dl = (pen - alpha_tilde * (*lambda)) / denom;
        let new_lam = (*lambda + raw_dl).max(0.0);
        let d_lambda = new_lam - *lambda;
        if d_lambda <= 0.0 {
            return;
        }
        *lambda = new_lam;

        let p = n_push_a * d_lambda;
        let inv_m1 = self.bodies[b1.0].inv_mass;
        if inv_m1 > 0.0 {
            self.bodies[b1.0].pos += p * inv_m1;
            self.bodies[b1.0].apply_angular_impulse(r1_w.cross(p));
        }
        let inv_m2 = self.bodies[b2.0].inv_mass;
        if inv_m2 > 0.0 {
            self.bodies[b2.0].pos -= p * inv_m2;
            self.bodies[b2.0].apply_angular_impulse(-(r2_w.cross(p)));
        }
    }

    /// Core XPBD positional projection between attachment offsets `r1_com` (body `b1`) and `r2_com` (body `b2`).
    /// Drives `p1 - p2 -> 0` (or along a specified direction `dir_opt` with scalar error `c`).
    /// Returns updated `lambda`.
    #[allow(clippy::too_many_arguments)]
    fn project_positional_vec(
        &mut self,
        b1: LinkId,
        r1_com: Vec3,
        b2: LinkId,
        r2_com: Vec3,
        delta_x: Vec3,
        compliance: f64,
        h: f64,
        lambda: &mut f64,
    ) {
        let c = delta_x.length();
        if c < 1e-13 {
            return;
        }
        let n = delta_x / c;
        self.project_positional_scalar(b1, r1_com, b2, r2_com, n, c, compliance, h, lambda);
    }

    #[allow(clippy::too_many_arguments)]
    fn project_positional_scalar(
        &mut self,
        b1: LinkId,
        r1_com: Vec3,
        b2: LinkId,
        r2_com: Vec3,
        n: Vec3,
        c: f64,
        compliance: f64,
        h: f64,
        lambda: &mut f64,
    ) {
        if c.abs() < 1e-13 || b1 == b2 {
            return;
        }
        let r1_w = self.bodies[b1.0].quat.rotate_vec3(r1_com);
        let r2_w = self.bodies[b2.0].quat.rotate_vec3(r2_com);

        let r1xn = r1_w.cross(n);
        let r2xn = r2_w.cross(n);
        let w1 = self.bodies[b1.0].inv_mass + self.bodies[b1.0].generalized_inv_inertia_scalar(r1xn);
        let w2 = self.bodies[b2.0].inv_mass + self.bodies[b2.0].generalized_inv_inertia_scalar(r2xn);

        let alpha_tilde = compliance / (h * h);
        let denom = w1 + w2 + alpha_tilde;
        if denom < 1e-15 {
            return;
        }
        let d_lambda = (-c - alpha_tilde * (*lambda)) / denom;
        *lambda += d_lambda;
        let p = n * d_lambda;

        let inv_m1 = self.bodies[b1.0].inv_mass;
        if inv_m1 > 0.0 {
            self.bodies[b1.0].pos += p * inv_m1;
            self.bodies[b1.0].apply_angular_impulse(r1_w.cross(p));
        }
        let inv_m2 = self.bodies[b2.0].inv_mass;
        if inv_m2 > 0.0 {
            self.bodies[b2.0].pos -= p * inv_m2;
            self.bodies[b2.0].apply_angular_impulse(-(r2_w.cross(p)));
        }
    }

    /// Core XPBD angular projection: applies desired relative rotation `dq_on_b1`
    /// (rotates body 1 toward `dq_on_b1` and body 2 opposite).
    fn project_angular(
        &mut self,
        b1: LinkId,
        b2: LinkId,
        dq_on_b1: Vec3,
        compliance: f64,
        h: f64,
        lambda: &mut f64,
    ) {
        let theta = dq_on_b1.length();
        if theta < 1e-13 || b1 == b2 {
            return;
        }
        let n = dq_on_b1 / theta;
        let w1 = self.bodies[b1.0].generalized_inv_inertia_scalar(n);
        let w2 = self.bodies[b2.0].generalized_inv_inertia_scalar(n);
        let alpha_tilde = compliance / (h * h);
        let denom = w1 + w2 + alpha_tilde;
        if denom < 1e-15 {
            return;
        }
        // Positive `theta` means body 1 needs `+` rotation along `n`, body 2 needs `-`.
        let d_lambda = (theta - alpha_tilde * (*lambda)) / denom;
        *lambda += d_lambda;
        let p = n * d_lambda;

        self.bodies[b1.0].apply_angular_impulse(p);
        self.bodies[b2.0].apply_angular_impulse(-p);
    }

    /// Advance the entire MJCF-superset constraint graph by `dt` seconds with optional joint drives.
    pub fn step(
        &mut self,
        rig: &RigGraph,
        dt: f64,
        drives: &HashMap<JointId, JointDrive>,
    ) -> XpbdStepReport {
        let substeps = self.config.substeps.max(1);
        let h = (dt / (substeps as f64)).max(1e-6);
        let iters = self.config.iterations_per_substep.max(1);

        let mut joint_drive_lambdas = vec![0.0f64; rig.joints.len()];

        for _sub in 0..substeps {
            // 1. Predict body positions & orientations
            for b in &mut self.bodies {
                b.prev_pos = b.pos;
                b.prev_quat = b.quat;
                if b.inv_mass > 0.0 {
                    b.vel += self.config.gravity * h;
                    b.pos += b.vel * h;
                    let dq = Quat::exp_so3(b.omega * h);
                    b.quat = dq.mul(b.quat).normalize();
                }
            }

            let mut j_pos_lambda = vec![0.0f64; rig.joints.len()];
            let mut j_ang_lambda = vec![0.0f64; rig.joints.len()];
            let mut j_lim_lambda = vec![0.0f64; rig.joints.len()];
            let mut j_drv_lambda = vec![0.0f64; rig.joints.len()];
            let mut eq_lambda = vec![0.0f64; rig.equalities.len()];
            let mut piston_lambda = vec![0.0f64; rig.pistons.len()];

            // 2. Gauss-Seidel XPBD constraint sweeps
            for _it in 0..iters {
                self.update_unwrapped_angles(rig);

                // (a) Joints
                for j in &rig.joints {
                    let ji = j.id.0;
                    let rt = self.joint_rt[ji].clone();
                    match &j.kind {
                        JointKind::Fixed => {
                            let p1 = self.bodies[j.parent.0].pos
                                + self.bodies[j.parent.0].quat.rotate_vec3(rt.r_parent_com);
                            let p2 = self.bodies[j.child.0].pos
                                + self.bodies[j.child.0].quat.rotate_vec3(rt.r_child_com);
                            self.project_positional_vec(
                                j.parent,
                                rt.r_parent_com,
                                j.child,
                                rt.r_child_com,
                                p1 - p2,
                                0.0,
                                h,
                                &mut j_pos_lambda[ji],
                            );
                            let q1 = self.bodies[j.parent.0].quat;
                            let q2 = self.bodies[j.child.0].quat;
                            let q1_target = q2.mul(rt.rest_rel_com.conjugate()).normalize();
                            let dq = q1_target.mul(q1.conjugate()).log_so3();
                            self.project_angular(
                                j.parent,
                                j.child,
                                dq,
                                0.0,
                                h,
                                &mut j_ang_lambda[ji],
                            );
                        }
                        JointKind::Hinge { range, .. } => {
                            // Align hinge axes a1 and a2
                            let a1 = self.bodies[j.parent.0]
                                .quat
                                .rotate_vec3(rt.axis_parent_com)
                                .normalize_or_zero();
                            let a2 = self.bodies[j.child.0]
                                .quat
                                .rotate_vec3(rt.axis_child_com)
                                .normalize_or_zero();
                            let cross = a1.cross(a2);
                            let dot = a1.dot(a2).clamp(-1.0, 1.0);
                            let dq_align = if cross.length() > 1e-12 {
                                cross.normalize_or_zero() * dot.acos()
                            } else if dot < 0.0 {
                                a1.any_orthogonal() * PI
                            } else {
                                Vec3::ZERO
                            };
                            self.project_angular(
                                j.parent,
                                j.child,
                                dq_align,
                                0.0,
                                h,
                                &mut j_ang_lambda[ji],
                            );

                            // Refresh angle after axis alignment
                            let wrapped = Self::measure_hinge_wrapped_static(
                                &self.bodies[j.parent.0],
                                &self.bodies[j.child.0],
                                &self.joint_rt[ji],
                            );
                            let delta = wrap_pi(wrapped - self.joint_rt[ji].prev_wrapped_angle);
                            self.joint_rt[ji].unwrapped_angle += delta;
                            self.joint_rt[ji].prev_wrapped_angle = wrapped;
                            let angle = self.joint_rt[ji].unwrapped_angle;

                            let a_world = self.bodies[j.parent.0]
                                .quat
                                .rotate_vec3(rt.axis_parent_com)
                                .normalize_or_zero();

                            // Angular limits
                            if let Some((lo, hi)) = *range {
                                if angle < lo {
                                    let err = lo - angle;
                                    self.project_angular(
                                        j.parent,
                                        j.child,
                                        -a_world * err,
                                        0.0,
                                        h,
                                        &mut j_lim_lambda[ji],
                                    );
                                } else if angle > hi {
                                    let err = hi - angle;
                                    self.project_angular(
                                        j.parent,
                                        j.child,
                                        -a_world * err,
                                        0.0,
                                        h,
                                        &mut j_lim_lambda[ji],
                                    );
                                }
                            }

                            // Motor drive
                            if let Some(JointDrive::Position { target, compliance }) =
                                drives.get(&j.id)
                            {
                                let clamped_target = match *range {
                                    Some((lo, hi)) => target.clamp(lo, hi),
                                    None => *target,
                                };
                                let wrapped_now = Self::measure_hinge_wrapped_static(
                                    &self.bodies[j.parent.0],
                                    &self.bodies[j.child.0],
                                    &self.joint_rt[ji],
                                );
                                let d2 = wrap_pi(wrapped_now - self.joint_rt[ji].prev_wrapped_angle);
                                self.joint_rt[ji].unwrapped_angle += d2;
                                self.joint_rt[ji].prev_wrapped_angle = wrapped_now;
                                let err = clamped_target - self.joint_rt[ji].unwrapped_angle;
                                let eff_comp = if self.config.avoid_collisions {
                                    compliance.max(2e-3)
                                } else {
                                    *compliance
                                };
                                self.project_angular(
                                    j.parent,
                                    j.child,
                                    -a_world * err,
                                    eff_comp,
                                    h,
                                    &mut j_drv_lambda[ji],
                                );
                            }

                            // Positional anchor
                            let p1 = self.bodies[j.parent.0].pos
                                + self.bodies[j.parent.0].quat.rotate_vec3(rt.r_parent_com);
                            let p2 = self.bodies[j.child.0].pos
                                + self.bodies[j.child.0].quat.rotate_vec3(rt.r_child_com);
                            self.project_positional_vec(
                                j.parent,
                                rt.r_parent_com,
                                j.child,
                                rt.r_child_com,
                                p1 - p2,
                                0.0,
                                h,
                                &mut j_pos_lambda[ji],
                            );
                        }
                        JointKind::Slider { range, .. } => {
                            // Lock orientation
                            let q1 = self.bodies[j.parent.0].quat;
                            let q2 = self.bodies[j.child.0].quat;
                            let q1_target = q2.mul(rt.rest_rel_com.conjugate()).normalize();
                            let dq = q1_target.mul(q1.conjugate()).log_so3();
                            self.project_angular(
                                j.parent,
                                j.child,
                                dq,
                                0.0,
                                h,
                                &mut j_ang_lambda[ji],
                            );

                            // Project only perpendicular to slide axis
                            let a = self.bodies[j.parent.0]
                                .quat
                                .rotate_vec3(rt.axis_parent_com)
                                .normalize_or_zero();
                            let p1 = self.bodies[j.parent.0].pos
                                + self.bodies[j.parent.0].quat.rotate_vec3(rt.r_parent_com);
                            let p2 = self.bodies[j.child.0].pos
                                + self.bodies[j.child.0].quat.rotate_vec3(rt.r_child_com);
                            let diff = p1 - p2;
                            let perp = diff - a * diff.dot(a);
                            self.project_positional_vec(
                                j.parent,
                                rt.r_parent_com,
                                j.child,
                                rt.r_child_com,
                                perp,
                                0.0,
                                h,
                                &mut j_pos_lambda[ji],
                            );

                            // Stroke limits
                            let stroke = Self::measure_slider_stroke_static(
                                &self.bodies[j.parent.0],
                                &self.bodies[j.child.0],
                                &rt,
                            );
                            if let Some((lo, hi)) = *range {
                                if stroke < lo {
                                    // p2 - p1 needs + (lo - stroke) along a => p1 - p2 error is +(lo - stroke) along a
                                    self.project_positional_scalar(
                                        j.parent,
                                        rt.r_parent_com,
                                        j.child,
                                        rt.r_child_com,
                                        a,
                                        lo - stroke,
                                        0.0,
                                        h,
                                        &mut j_lim_lambda[ji],
                                    );
                                } else if stroke > hi {
                                    self.project_positional_scalar(
                                        j.parent,
                                        rt.r_parent_com,
                                        j.child,
                                        rt.r_child_com,
                                        a,
                                        hi - stroke,
                                        0.0,
                                        h,
                                        &mut j_lim_lambda[ji],
                                    );
                                }
                            }

                            // Linear drive
                            if let Some(JointDrive::Position { target, compliance }) =
                                drives.get(&j.id)
                            {
                                let clamped = match *range {
                                    Some((lo, hi)) => target.clamp(lo, hi),
                                    None => *target,
                                };
                                let s_now = Self::measure_slider_stroke_static(
                                    &self.bodies[j.parent.0],
                                    &self.bodies[j.child.0],
                                    &rt,
                                );
                                let eff_comp = if self.config.avoid_collisions {
                                    compliance.max(2e-3)
                                } else {
                                    *compliance
                                };
                                self.project_positional_scalar(
                                    j.parent,
                                    rt.r_parent_com,
                                    j.child,
                                    rt.r_child_com,
                                    a,
                                    clamped - s_now,
                                    eff_comp,
                                    h,
                                    &mut j_drv_lambda[ji],
                                );
                            }
                        }
                        JointKind::Ball { swing_limit, twist_limit } => {
                            let p1 = self.bodies[j.parent.0].pos
                                + self.bodies[j.parent.0].quat.rotate_vec3(rt.r_parent_com);
                            let p2 = self.bodies[j.child.0].pos
                                + self.bodies[j.child.0].quat.rotate_vec3(rt.r_child_com);
                            self.project_positional_vec(
                                j.parent,
                                rt.r_parent_com,
                                j.child,
                                rt.r_child_com,
                                p1 - p2,
                                0.0,
                                h,
                                &mut j_pos_lambda[ji],
                            );

                            // Swing cone limit
                            let a1 = self.bodies[j.parent.0]
                                .quat
                                .rotate_vec3(rt.axis_parent_com)
                                .normalize_or_zero();
                            let a2 = self.bodies[j.child.0]
                                .quat
                                .rotate_vec3(rt.axis_child_com)
                                .normalize_or_zero();
                            if let Some(max_swing) = *swing_limit {
                                let swing_angle = a1.dot(a2).clamp(-1.0, 1.0).acos();
                                if swing_angle > max_swing {
                                    let axis = a1.cross(a2).normalize_or_zero();
                                    let excess = swing_angle - max_swing;
                                    self.project_angular(
                                        j.parent,
                                        j.child,
                                        axis * excess,
                                        0.0,
                                        h,
                                        &mut j_lim_lambda[ji],
                                    );
                                }
                            }
                            // Decoupled twist limit around bisector n = norm(a1 + a2)
                            if let Some((t_lo, t_hi)) = *twist_limit {
                                let bisector = (a1 + a2).normalize_or_zero();
                                if bisector.length_sq() > 0.5 {
                                    let b1 = self.bodies[j.parent.0]
                                        .quat
                                        .rotate_vec3(rt.ref_parent_com);
                                    let b1 = (b1 - bisector * b1.dot(bisector)).normalize_or_zero();
                                    let b2 = self.bodies[j.child.0]
                                        .quat
                                        .rotate_vec3(rt.ref_child_com);
                                    let b2 = (b2 - bisector * b2.dot(bisector)).normalize_or_zero();
                                    let twist = b1.cross(b2).dot(bisector).atan2(b1.dot(b2));
                                    if twist < t_lo {
                                        self.project_angular(
                                            j.parent,
                                            j.child,
                                            -bisector * (t_lo - twist),
                                            0.0,
                                            h,
                                            &mut j_ang_lambda[ji],
                                        );
                                    } else if twist > t_hi {
                                        self.project_angular(
                                            j.parent,
                                            j.child,
                                            -bisector * (t_hi - twist),
                                            0.0,
                                            h,
                                            &mut j_ang_lambda[ji],
                                        );
                                    }
                                }
                            }
                        }
                    }
                }

                // (b) Equality constraints (closed-loop connects, welds, gear ratios)
                self.update_unwrapped_angles(rig);
                for (ei, eq) in rig.equalities.iter().enumerate() {
                    match eq {
                        EqualityConstraint::Connect {
                            link_a,
                            anchor_a,
                            link_b,
                            anchor_b,
                            compliance,
                            ..
                        } => {
                            let ra = self.bodies[link_a.0].link_point_to_com_local(*anchor_a);
                            let rb = self.bodies[link_b.0].link_point_to_com_local(*anchor_b);
                            let pa = self.bodies[link_a.0].pos
                                + self.bodies[link_a.0].quat.rotate_vec3(ra);
                            let pb = self.bodies[link_b.0].pos
                                + self.bodies[link_b.0].quat.rotate_vec3(rb);
                            self.project_positional_vec(
                                *link_a,
                                ra,
                                *link_b,
                                rb,
                                pa - pb,
                                *compliance,
                                h,
                                &mut eq_lambda[ei],
                            );
                        }
                        EqualityConstraint::Weld {
                            link_a,
                            anchor_a,
                            link_b,
                            anchor_b,
                            rel_rot,
                            compliance,
                            ..
                        } => {
                            let ra = self.bodies[link_a.0].link_point_to_com_local(*anchor_a);
                            let rb = self.bodies[link_b.0].link_point_to_com_local(*anchor_b);
                            let pa = self.bodies[link_a.0].pos
                                + self.bodies[link_a.0].quat.rotate_vec3(ra);
                            let pb = self.bodies[link_b.0].pos
                                + self.bodies[link_b.0].quat.rotate_vec3(rb);
                            self.project_positional_vec(
                                *link_a,
                                ra,
                                *link_b,
                                rb,
                                pa - pb,
                                *compliance,
                                h,
                                &mut eq_lambda[ei],
                            );
                            let qa = self.bodies[link_a.0].link_world_transform().rot;
                            let qb = self.bodies[link_b.0].link_world_transform().rot;
                            let qa_target = qb.mul(rel_rot.conjugate()).normalize();
                            let dq = qa_target.mul(qa.conjugate()).log_so3();
                            let mut ang_lam = 0.0;
                            self.project_angular(*link_a, *link_b, dq, *compliance, h, &mut ang_lam);
                        }
                        EqualityConstraint::GearCouple {
                            master_joint,
                            slave_joint,
                            ratio,
                            phase_offset,
                            compliance,
                            ..
                        } => {
                            let mj = &rig.joints[master_joint.0];
                            let sj = &rig.joints[slave_joint.0];
                            let theta1 = self.joint_rt[mj.id.0].unwrapped_angle
                                - self.joint_rt[mj.id.0].initial_angle;
                            let theta2 = self.joint_rt[sj.id.0].unwrapped_angle
                                - self.joint_rt[sj.id.0].initial_angle;
                            let c = theta2 - (*ratio) * theta1 - (*phase_offset);
                            if c.abs() > 1e-13 {
                                let a1 = self.bodies[mj.parent.0]
                                    .quat
                                    .rotate_vec3(self.joint_rt[mj.id.0].axis_parent_com)
                                    .normalize_or_zero();
                                let a2 = self.bodies[sj.parent.0]
                                    .quat
                                    .rotate_vec3(self.joint_rt[sj.id.0].axis_parent_com)
                                    .normalize_or_zero();

                                let wm = (*ratio * *ratio)
                                    * (self.bodies[mj.child.0].generalized_inv_inertia_scalar(a1)
                                        + self.bodies[mj.parent.0]
                                            .generalized_inv_inertia_scalar(a1));
                                let ws = self.bodies[sj.child.0].generalized_inv_inertia_scalar(a2)
                                    + self.bodies[sj.parent.0].generalized_inv_inertia_scalar(a2);
                                let alpha_tilde = *compliance / (h * h);
                                let denom = wm + ws + alpha_tilde;
                                if denom > 1e-15 {
                                    let d_lam = (-c - alpha_tilde * eq_lambda[ei]) / denom;
                                    eq_lambda[ei] += d_lam;

                                    // Slave child += d_lam * a2, slave parent -= d_lam * a2
                                    self.bodies[sj.child.0].apply_angular_impulse(a2 * d_lam);
                                    self.bodies[sj.parent.0].apply_angular_impulse(-a2 * d_lam);

                                    // Master child -= rho * d_lam * a1, master parent += rho * d_lam * a1
                                    let m_imp = a1 * (-*ratio * d_lam);
                                    self.bodies[mj.child.0].apply_angular_impulse(m_imp);
                                    self.bodies[mj.parent.0].apply_angular_impulse(-m_imp);
                                }
                            }
                        }
                    }
                }

                // (c) Hydraulic pistons: enforce stroke distance limits between base & target anchors
                for (pi, piston) in rig.pistons.iter().enumerate() {
                    let rb = self.bodies[piston.base_link.0]
                        .link_point_to_com_local(piston.base_anchor);
                    let rt_pt = self.bodies[piston.target_link.0]
                        .link_point_to_com_local(piston.target_anchor);
                    let pb = self.bodies[piston.base_link.0].pos
                        + self.bodies[piston.base_link.0].quat.rotate_vec3(rb);
                    let pt = self.bodies[piston.target_link.0].pos
                        + self.bodies[piston.target_link.0].quat.rotate_vec3(rt_pt);
                    let diff = pt - pb;
                    let dist = diff.length();
                    if dist > 1e-9 {
                        let n = diff / dist;
                        let (s_min, s_max) = piston.stroke_range;
                        if dist < s_min {
                            self.project_positional_scalar(
                                piston.base_link,
                                rb,
                                piston.target_link,
                                rt_pt,
                                n,
                                s_min - dist,
                                piston.compliance,
                                h,
                                &mut piston_lambda[pi],
                            );
                        } else if dist > s_max {
                            self.project_positional_scalar(
                                piston.base_link,
                                rb,
                                piston.target_link,
                                rt_pt,
                                n,
                                s_max - dist,
                                piston.compliance,
                                h,
                                &mut piston_lambda[pi],
                            );
                        }
                    }
                }

                // (d) Active unilateral GJK/EPA self-collision & penetration prevention
                if self.config.avoid_collisions {
                    if let (Some(colliders), Some(mut scratch)) =
                        (self.colliders.take(), self.col_scratch.take())
                    {
                        let margin = self.config.collision_margin;
                        let comp = self.config.contact_compliance;
                        for _c_pass in 0..2 {
                            for (bi, b) in self.bodies.iter().enumerate() {
                                self.pose_scratch[bi] = b.link_world_transform();
                            }
                            colliders.detect_contacts_into(
                                &self.pose_scratch,
                                margin,
                                &mut scratch,
                            );
                            if scratch.contacts.is_empty() {
                                break;
                            }
                            for contact in &scratch.contacts {
                                let mut c_lam = 0.0;
                                self.project_unilateral_contact(contact, margin, comp, h, &mut c_lam);
                            }
                            // Re-anchor hard joint pins so repulsive contacts never pull hinges apart
                            for (ji, j) in rig.joints.iter().enumerate() {
                                if matches!(j.kind, JointKind::Slider { .. }) {
                                    continue;
                                }
                                let rt = &self.joint_rt[ji];
                                let p1 = self.bodies[j.parent.0].pos
                                    + self.bodies[j.parent.0].quat.rotate_vec3(rt.r_parent_com);
                                let p2 = self.bodies[j.child.0].pos
                                    + self.bodies[j.child.0].quat.rotate_vec3(rt.r_child_com);
                                let mut pin_lam = 0.0;
                                self.project_positional_vec(
                                    j.parent,
                                    rt.r_parent_com,
                                    j.child,
                                    rt.r_child_com,
                                    p1 - p2,
                                    0.0,
                                    h,
                                    &mut pin_lam,
                                );
                            }
                        }
                        self.colliders = Some(colliders);
                        self.col_scratch = Some(scratch);
                    }
                }
            }

            // 3. Derive velocities & apply damping
            let damp = (1.0 - self.config.velocity_damping).clamp(0.0, 1.0);
            for b in &mut self.bodies {
                if b.inv_mass > 0.0 {
                    b.vel = ((b.pos - b.prev_pos) / h) * damp;
                    let dq = b.quat.mul(b.prev_quat.conjugate());
                    b.omega = (dq.log_so3() / h) * damp;
                }
            }

            for (ji, &lam) in j_drv_lambda.iter().enumerate() {
                let torque = (lam / (h * h)).abs();
                if torque > joint_drive_lambdas[ji] {
                    joint_drive_lambdas[ji] = torque;
                }
            }
        }

        // 4. Coaxially align hydraulic piston cylinder & rod sub-links to their mount anchors
        let mut piston_strokes = Vec::with_capacity(rig.pistons.len());
        for piston in &rig.pistons {
            let base_tf = self.bodies[piston.base_link.0].link_world_transform();
            let target_tf = self.bodies[piston.target_link.0].link_world_transform();
            let p_base = base_tf.transform_point(piston.base_anchor);
            let p_target = target_tf.transform_point(piston.target_anchor);
            let dir = p_target - p_base;
            let stroke = dir.length();
            piston_strokes.push((piston.name.clone(), stroke));

            if stroke > 1e-9 {
                let axis = dir / stroke;
                let rot = Quat::from_rotation_arc(Vec3::Z, axis);
                let half_z = |lid: LinkId| -> f64 {
                    rig.links
                        .get(lid.0)
                        .and_then(|l| l.mesh.as_ref())
                        .and_then(|m| {
                            if m.positions.is_empty() {
                                None
                            } else {
                                let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
                                for p in &m.positions {
                                    lo = lo.min(p.z);
                                    hi = hi.max(p.z);
                                }
                                let hz = 0.5 * (hi - lo);
                                (hz > 1e-6).then_some(hz)
                            }
                        })
                        .unwrap_or(0.25 * stroke)
                };
                let cyl_pos = p_base + axis * half_z(piston.cylinder_link);
                let rod_pos = p_target - axis * half_z(piston.rod_link);
                if piston.cylinder_link.0 < self.bodies.len() {
                    self.bodies[piston.cylinder_link.0]
                        .set_link_world_transform(Transform::from_pos_rot(cyl_pos, rot));
                }
                if piston.rod_link.0 < self.bodies.len() {
                    self.bodies[piston.rod_link.0]
                        .set_link_world_transform(Transform::from_pos_rot(rod_pos, rot));
                }
            }
        }

        self.update_unwrapped_angles(rig);

        // 5. Measure final anchor & closed-loop residuals
        let mut max_joint_anchor_error_m = 0.0f64;
        let mut max_loop_residual_m = 0.0f64;
        for j in &rig.joints {
            if matches!(j.kind, JointKind::Slider { .. }) {
                continue;
            }
            let rt = &self.joint_rt[j.id.0];
            let p1 = self.bodies[j.parent.0].pos
                + self.bodies[j.parent.0].quat.rotate_vec3(rt.r_parent_com);
            let p2 = self.bodies[j.child.0].pos
                + self.bodies[j.child.0].quat.rotate_vec3(rt.r_child_com);
            let err = (p1 - p2).length();
            max_joint_anchor_error_m = max_joint_anchor_error_m.max(err);
            if j.is_loop_closure {
                max_loop_residual_m = max_loop_residual_m.max(err);
            }
        }
        for eq in &rig.equalities {
            match eq {
                EqualityConstraint::Connect { link_a, anchor_a, link_b, anchor_b, .. }
                | EqualityConstraint::Weld { link_a, anchor_a, link_b, anchor_b, .. } => {
                    let pa = self.bodies[link_a.0]
                        .link_world_transform()
                        .transform_point(*anchor_a);
                    let pb = self.bodies[link_b.0]
                        .link_world_transform()
                        .transform_point(*anchor_b);
                    max_loop_residual_m = max_loop_residual_m.max((pa - pb).length());
                }
                EqualityConstraint::GearCouple { .. } => {}
            }
        }

        let joint_angles = self.joint_rt.iter().map(|rt| rt.unwrapped_angle).collect();
        let joint_torques_nm = joint_drive_lambdas
            .into_iter()
            .enumerate()
            .map(|(i, t)| (JointId(i), t))
            .collect();

        let (active_contacts, min_clearance_m) = if self.config.avoid_collisions {
            if let (Some(colliders), Some(mut scratch)) =
                (self.colliders.as_ref(), self.col_scratch.take())
            {
                for (bi, b) in self.bodies.iter().enumerate() {
                    self.pose_scratch[bi] = b.link_world_transform();
                }
                colliders.detect_contacts_into(
                    &self.pose_scratch,
                    self.config.collision_margin,
                    &mut scratch,
                );
                let cnt = scratch.contacts.len();
                let mc = scratch
                    .contacts
                    .iter()
                    .map(|c| c.signed_dist)
                    .fold(f64::INFINITY, f64::min);
                self.col_scratch = Some(scratch);
                (cnt, mc)
            } else {
                (0, f64::INFINITY)
            }
        } else {
            (0, f64::INFINITY)
        };

        XpbdStepReport {
            max_loop_residual_m,
            max_joint_anchor_error_m,
            joint_angles,
            joint_torques_nm,
            piston_strokes,
            active_contacts,
            min_clearance_m,
        }
    }
}
