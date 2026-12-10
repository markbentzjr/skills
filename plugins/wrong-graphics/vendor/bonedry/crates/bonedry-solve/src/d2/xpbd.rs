//! Müller et al. (2020) Rigid-Body XPBD Physics Solver in `SE(2)`.
//!
//! Supports revolute (limits + position/velocity motors + torque recovery), prismatic,
//! distance, spring, wheel suspension, weld, closed-loop pin/weld linkages (`< 1e-6 m`),
//! gear ratios, hydraulic pistons, 2-point contact manifolds, Coulomb friction, and restitution.

use crate::d2::collision::{ColliderSet2D, ContactManifold2D};
use bonedry_core::d2::{angle_diff, wrap_angle_pi};
use bonedry_core::{
    EqualityConstraint2D, JointId, JointKind2D, LinkId, Rig2D, Rot2, Transform2D, Vec2,
};
use std::collections::HashMap;

/// Configuration for [`XpbdSolver2D`].
#[derive(Debug, Clone)]
pub struct XpbdConfig2D {
    pub substeps: usize,
    pub iterations_per_substep: usize,
    pub velocity_damping: f64,
    pub angular_damping: f64,
    pub gravity: Vec2,
    pub enable_contacts: bool,
    pub collision_margin: f64,
    pub contact_compliance: f64,
}

impl Default for XpbdConfig2D {
    fn default() -> Self {
        Self {
            substeps: 12,
            iterations_per_substep: 6,
            velocity_damping: 0.02,
            angular_damping: 0.04,
            gravity: Vec2::new(0.0, -9.81),
            enable_contacts: true,
            collision_margin: 0.0,
            contact_compliance: 0.0,
        }
    }
}

/// Motor drive target for a 2D joint.
#[derive(Debug, Clone, Copy)]
pub enum JointDrive2D {
    Position { target: f64, compliance: f64 },
    Velocity { target_vel: f64, max_torque: f64 },
}

/// Per-step diagnostics from [`XpbdSolver2D::step`].
#[derive(Debug, Clone, Default)]
pub struct XpbdStepReport2D {
    pub max_loop_residual_m: f64,
    pub max_joint_anchor_error_m: f64,
    pub joint_values: Vec<f64>,
    pub joint_torques_nm: Vec<(JointId, f64)>,
    pub active_contacts: usize,
}

#[derive(Debug, Clone)]
struct Body2D {
    pos: Vec2,
    angle: f64,
    prev_pos: Vec2,
    prev_angle: f64,
    vel: Vec2,
    omega: f64,
    inv_mass: f64,
    inv_inertia: f64,
    /// Offset of CoM in link-local space.
    com_local: Vec2,
    scale: Vec2,
}

impl Body2D {
    #[inline]
    fn rot(&self) -> Rot2 {
        Rot2::from_angle(self.angle)
    }

    #[inline]
    fn link_world_transform(&self) -> Transform2D {
        let r = self.rot();
        let link_pos = self.pos - r.rotate(self.com_local);
        Transform2D { pos: link_pos, rot: r, scale: self.scale, shear: Vec2::ZERO }
    }

    #[inline]
    fn world_point_from_com_local(&self, r_com: Vec2) -> Vec2 {
        self.pos + self.rot().rotate(r_com)
    }

    #[inline]
    fn world_r_from_com_local(&self, r_com: Vec2) -> Vec2 {
        self.rot().rotate(r_com)
    }

    #[inline]
    fn point_velocity(&self, r_world: Vec2) -> Vec2 {
        self.vel + Vec2::cross_scalar_vec(self.omega, r_world)
    }

    #[inline]
    fn generalized_inv_mass(&self, r_world: Vec2, normal: Vec2) -> f64 {
        if self.inv_mass == 0.0 {
            return 0.0;
        }
        let rn = r_world.cross(normal);
        self.inv_mass + rn * rn * self.inv_inertia
    }

    #[inline]
    fn apply_positional_impulse(&mut self, impulse: Vec2, r_world: Vec2) {
        if self.inv_mass == 0.0 {
            return;
        }
        self.pos += impulse * self.inv_mass;
        self.angle += r_world.cross(impulse) * self.inv_inertia;
    }

    #[inline]
    fn apply_velocity_impulse(&mut self, impulse: Vec2, r_world: Vec2) {
        if self.inv_mass == 0.0 {
            return;
        }
        self.vel += impulse * self.inv_mass;
        self.omega += r_world.cross(impulse) * self.inv_inertia;
    }
}

#[derive(Debug, Clone)]
struct JointRuntime2D {
    r_parent_com: Vec2,
    r_child_com: Vec2,
    axis_parent: Vec2,
    prev_wrapped: f64,
    unwrapped: f64,
    initial_angle: f64,
}

#[derive(Debug, Clone)]
struct ActiveContact {
    link_a: usize,
    link_b: Option<usize>,
    r_a_local: Vec2,
    r_b_local: Vec2,
    world_b_static: Vec2,
    normal: Vec2,
    friction: f64,
    restitution: f64,
    lambda_n: f64,
    pre_vn: f64,
}

/// Pure-Rust `SE(2)` Rigid-Body XPBD Physics & Closed-Loop Mechanism Solver.
pub struct XpbdSolver2D {
    bodies: Vec<Body2D>,
    joint_rt: Vec<JointRuntime2D>,
    colliders: ColliderSet2D,
    pub config: XpbdConfig2D,
}

impl XpbdSolver2D {
    #[must_use]
    pub fn from_rig(rig: &Rig2D, config: XpbdConfig2D) -> Self {
        // Propagate static flag across Fixed joints anchored to a static parent
        let mut eff_static: Vec<bool> = rig.links.iter().map(|l| l.is_static).collect();
        let mut changed = true;
        while changed {
            changed = false;
            for j in &rig.joints {
                if matches!(j.kind, JointKind2D::Fixed)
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
            let com_w = link.rest_world.transform_point(link.inertial.com_local);
            let ang = link.rest_world.rot.angle();
            let (inv_mass, inv_inertia) = if eff_static[li] || link.inertial.mass <= 1e-12 {
                (0.0, 0.0)
            } else {
                (
                    1.0 / link.inertial.mass,
                    if link.inertial.inertia_z > 1e-15 {
                        1.0 / link.inertial.inertia_z
                    } else {
                        0.0
                    },
                )
            };
            bodies.push(Body2D {
                pos: com_w,
                angle: ang,
                prev_pos: com_w,
                prev_angle: ang,
                vel: Vec2::ZERO,
                omega: 0.0,
                inv_mass,
                inv_inertia,
                com_local: link.inertial.com_local,
                scale: link.rest_world.scale,
            });
        }

        let mut joint_rt = Vec::with_capacity(rig.joints.len());
        for j in &rig.joints {
            let bp = &bodies[j.parent.0];
            let bc = &bodies[j.child.0];
            let r_parent_com = j.anchor_parent - bp.com_local;
            let r_child_com = j.anchor_child - bc.com_local;
            let rel = wrap_angle_pi(bc.angle - bp.angle - j.rest_rel_angle);
            joint_rt.push(JointRuntime2D {
                r_parent_com,
                r_child_com,
                axis_parent: j.axis_parent.normalize_or_zero(),
                prev_wrapped: rel,
                unwrapped: rel,
                initial_angle: rel,
            });
        }

        let colliders = ColliderSet2D::from_rig(rig);
        Self { bodies, joint_rt, colliders, config }
    }

    pub fn set_link_velocity(&mut self, link_id: LinkId, vel: Vec2, omega: f64) {
        if let Some(b) = self.bodies.get_mut(link_id.0) {
            if b.inv_mass > 0.0 {
                b.vel = vel;
                b.omega = omega;
            }
        }
    }

    pub fn apply_link_impulse(&mut self, link_id: LinkId, impulse: Vec2, angular_impulse: f64) {
        if let Some(b) = self.bodies.get_mut(link_id.0) {
            if b.inv_mass > 0.0 {
                b.vel += impulse * b.inv_mass;
                b.omega += angular_impulse * b.inv_inertia;
            }
        }
    }

    #[must_use]
    pub fn link_transforms(&self) -> Vec<Transform2D> {
        self.bodies.iter().map(Body2D::link_world_transform).collect()
    }

    #[must_use]
    pub fn link_angles(&self) -> Vec<f64> {
        self.bodies.iter().map(|b| b.angle).collect()
    }

    fn update_joint_angle_tracking(&mut self, rig: &Rig2D) {
        for (ji, j) in rig.joints.iter().enumerate() {
            let bp = &self.bodies[j.parent.0];
            let bc = &self.bodies[j.child.0];
            let wrapped = wrap_angle_pi(bc.angle - bp.angle - j.rest_rel_angle);
            let delta = wrap_angle_pi(wrapped - self.joint_rt[ji].prev_wrapped);
            self.joint_rt[ji].unwrapped += delta;
            self.joint_rt[ji].prev_wrapped = wrapped;
        }
    }

    fn solve_positional_pin(
        bodies: &mut [Body2D],
        ia: usize,
        ra_com: Vec2,
        ib: usize,
        rb_com: Vec2,
        compliance: f64,
        h: f64,
    ) {
        let ra_w = bodies[ia].world_r_from_com_local(ra_com);
        let rb_w = bodies[ib].world_r_from_com_local(rb_com);
        let pa = bodies[ia].pos + ra_w;
        let pb = bodies[ib].pos + rb_w;
        let diff = pa - pb;
        let c = diff.length();
        if c < 1e-12 {
            return;
        }
        let n = diff / c;
        let w1 = bodies[ia].generalized_inv_mass(ra_w, n);
        let w2 = bodies[ib].generalized_inv_mass(rb_w, n);
        let alpha_tilde = compliance / (h * h);
        let denom = w1 + w2 + alpha_tilde;
        if denom <= 1e-15 {
            return;
        }
        let dlambda = -c / denom;
        let p = n * dlambda;
        bodies[ia].apply_positional_impulse(p, ra_w);
        bodies[ib].apply_positional_impulse(-p, rb_w);
    }

    fn solve_angular_error(
        bodies: &mut [Body2D],
        ia: usize,
        ib: usize,
        err: f64,
        compliance: f64,
        h: f64,
    ) -> f64 {
        Self::solve_angular_error_clamped(bodies, ia, ib, err, compliance, h, None)
    }

    fn solve_angular_error_clamped(
        bodies: &mut [Body2D],
        ia: usize,
        ib: usize,
        err: f64,
        compliance: f64,
        h: f64,
        max_torque: Option<f64>,
    ) -> f64 {
        if err.abs() < 1e-12 {
            return 0.0;
        }
        let w1 = bodies[ia].inv_inertia;
        let w2 = bodies[ib].inv_inertia;
        let alpha_tilde = compliance / (h * h);
        let denom = w1 + w2 + alpha_tilde;
        if denom <= 1e-15 {
            return 0.0;
        }
        let mut dlambda = -err / denom;
        if let Some(mt) = max_torque {
            let lim = mt.abs() * h * h;
            dlambda = dlambda.clamp(-lim, lim);
        }
        bodies[ia].angle -= dlambda * w1;
        bodies[ib].angle += dlambda * w2;
        dlambda / (h * h)
    }

    /// Advance the 2D physics & mechanism state by `dt` seconds with optional joint drives.
    pub fn step(
        &mut self,
        rig: &Rig2D,
        dt: f64,
        drives: &HashMap<JointId, JointDrive2D>,
    ) -> XpbdStepReport2D {
        let substeps = self.config.substeps.max(1);
        let h = (dt / (substeps as f64)).max(1e-5);
        let iters = self.config.iterations_per_substep.max(1);
        let mut peak_torques = vec![0.0f64; rig.joints.len()];
        let mut last_contact_count = 0usize;

        for _ in 0..substeps {
            // 1. Predict positions & angles under gravity
            for b in &mut self.bodies {
                b.prev_pos = b.pos;
                b.prev_angle = b.angle;
                if b.inv_mass > 0.0 {
                    b.vel += self.config.gravity * h;
                    b.pos += b.vel * h;
                    b.angle += b.omega * h;
                }
            }

            // 2. Collect contacts once per substep (with pre-solve normal velocity for restitution)
            let mut active_contacts: Vec<ActiveContact> = Vec::new();
            if self.config.enable_contacts {
                let poses = self.link_transforms();
                let manifolds: Vec<ContactManifold2D> =
                    self.colliders.detect_contacts(rig, &poses, self.config.collision_margin);
                for m in manifolds {
                    for cp in m.points {
                        let ia = m.link_a.0;
                        let r_a_w = cp.point_a - self.bodies[ia].pos;
                        let r_a_local = self.bodies[ia].rot().unrotate(r_a_w);
                        let (r_b_local, r_b_w, v_b) = if let Some(lb) = m.link_b {
                            let rb_w = cp.point_b - self.bodies[lb.0].pos;
                            let rb_l = self.bodies[lb.0].rot().unrotate(rb_w);
                            (rb_l, rb_w, self.bodies[lb.0].point_velocity(rb_w))
                        } else {
                            (Vec2::ZERO, Vec2::ZERO, Vec2::ZERO)
                        };
                        let v_a = self.bodies[ia].point_velocity(r_a_w);
                        let pre_vn = (v_a - v_b).dot(cp.normal);
                        let _ = r_b_w;
                        active_contacts.push(ActiveContact {
                            link_a: ia,
                            link_b: m.link_b.map(|id| id.0),
                            r_a_local,
                            r_b_local,
                            world_b_static: cp.point_b,
                            normal: cp.normal,
                            friction: m.friction,
                            restitution: m.restitution,
                            lambda_n: 0.0,
                            pre_vn,
                        });
                    }
                }
            }
            last_contact_count = last_contact_count.max(active_contacts.len());

            // 3. Gauss-Seidel XPBD constraint iterations
            for _ in 0..iters {
                // 3a. Joints
                for (ji, j) in rig.joints.iter().enumerate() {
                    let ip = j.parent.0;
                    let ic = j.child.0;
                    let rt = &self.joint_rt[ji];
                    let r_p = rt.r_parent_com;
                    let r_c = rt.r_child_com;

                    match j.kind {
                        JointKind2D::Fixed => {
                            Self::solve_positional_pin(&mut self.bodies, ip, r_p, ic, r_c, 0.0, h);
                            let err = wrap_angle_pi(
                                self.bodies[ic].angle - self.bodies[ip].angle - j.rest_rel_angle,
                            );
                            Self::solve_angular_error(&mut self.bodies, ip, ic, err, 0.0, h);
                        }
                        JointKind2D::Weld { compliance } => {
                            Self::solve_positional_pin(
                                &mut self.bodies,
                                ip,
                                r_p,
                                ic,
                                r_c,
                                compliance,
                                h,
                            );
                            let err = wrap_angle_pi(
                                self.bodies[ic].angle - self.bodies[ip].angle - j.rest_rel_angle,
                            );
                            Self::solve_angular_error(&mut self.bodies, ip, ic, err, compliance, h);
                        }
                        JointKind2D::Revolute { range } => {
                            Self::solve_positional_pin(&mut self.bodies, ip, r_p, ic, r_c, 0.0, h);
                            let wrapped = wrap_angle_pi(
                                self.bodies[ic].angle - self.bodies[ip].angle - j.rest_rel_angle,
                            );
                            let cur_ang = rt.unwrapped + wrap_angle_pi(wrapped - rt.prev_wrapped);

                            if let Some((lo, hi)) = range {
                                if cur_ang < lo {
                                    let tau = Self::solve_angular_error(
                                        &mut self.bodies,
                                        ip,
                                        ic,
                                        cur_ang - lo,
                                        0.0,
                                        h,
                                    );
                                    peak_torques[ji] = peak_torques[ji].max(tau.abs());
                                } else if cur_ang > hi {
                                    let tau = Self::solve_angular_error(
                                        &mut self.bodies,
                                        ip,
                                        ic,
                                        cur_ang - hi,
                                        0.0,
                                        h,
                                    );
                                    peak_torques[ji] = peak_torques[ji].max(tau.abs());
                                }
                            }

                            if let Some(drive) = drives.get(&j.id) {
                                match *drive {
                                    JointDrive2D::Position { target, compliance } => {
                                        let err = cur_ang - target;
                                        let tau = Self::solve_angular_error_clamped(
                                            &mut self.bodies,
                                            ip,
                                            ic,
                                            err,
                                            compliance,
                                            h,
                                            j.max_torque,
                                        );
                                        peak_torques[ji] = peak_torques[ji].max(tau.abs());
                                    }
                                    JointDrive2D::Velocity { target_vel, max_torque } => {
                                        let step_target = cur_ang + target_vel * h;
                                        let err = cur_ang - step_target;
                                        let lim = match (j.max_torque, max_torque > 0.0) {
                                            (Some(a), true) => Some(a.min(max_torque)),
                                            (Some(a), false) => Some(a),
                                            (None, true) => Some(max_torque),
                                            (None, false) => None,
                                        };
                                        let tau = Self::solve_angular_error_clamped(
                                            &mut self.bodies,
                                            ip,
                                            ic,
                                            err,
                                            1e-4,
                                            h,
                                            lim,
                                        );
                                        peak_torques[ji] = peak_torques[ji].max(tau.abs());
                                    }
                                }
                            }
                        }
                        JointKind2D::Prismatic { range, .. } => {
                            // Keep angle locked + constrain child anchor onto parent's slide line
                            let err_a = wrap_angle_pi(
                                self.bodies[ic].angle - self.bodies[ip].angle - j.rest_rel_angle,
                            );
                            Self::solve_angular_error(&mut self.bodies, ip, ic, err_a, 0.0, h);

                            let ra_w = self.bodies[ip].world_r_from_com_local(r_p);
                            let rb_w = self.bodies[ic].world_r_from_com_local(r_c);
                            let pa = self.bodies[ip].pos + ra_w;
                            let pb = self.bodies[ic].pos + rb_w;
                            let axis_w = self.bodies[ip].rot().rotate(rt.axis_parent).normalize_or_zero();
                            let perp_w = axis_w.perp();
                            let diff = pb - pa;
                            // Zero perpendicular offset
                            let off_perp = diff.dot(perp_w);
                            if off_perp.abs() > 1e-12 {
                                let w1 = self.bodies[ip].generalized_inv_mass(ra_w, perp_w);
                                let w2 = self.bodies[ic].generalized_inv_mass(rb_w, perp_w);
                                if w1 + w2 > 1e-15 {
                                    let p = perp_w * (off_perp / (w1 + w2));
                                    self.bodies[ip].apply_positional_impulse(p, ra_w);
                                    self.bodies[ic].apply_positional_impulse(-p, rb_w);
                                }
                            }
                            let s = diff.dot(axis_w);
                            let mut target_s: Option<(f64, f64)> = None;
                            if let Some((lo, hi)) = range {
                                if s < lo {
                                    target_s = Some((lo, 0.0));
                                } else if s > hi {
                                    target_s = Some((hi, 0.0));
                                }
                            }
                            if let Some(JointDrive2D::Position { target, compliance }) = drives.get(&j.id) {
                                let clamped = if let Some((lo, hi)) = range {
                                    target.clamp(lo, hi)
                                } else {
                                    *target
                                };
                                target_s = Some((clamped, *compliance));
                            }
                            if let Some((ts, comp)) = target_s {
                                let es = s - ts;
                                let w1 = self.bodies[ip].generalized_inv_mass(ra_w, axis_w);
                                let w2 = self.bodies[ic].generalized_inv_mass(rb_w, axis_w);
                                let denom = w1 + w2 + comp / (h * h);
                                if denom > 1e-15 {
                                    let p = axis_w * (es / denom);
                                    self.bodies[ip].apply_positional_impulse(p, ra_w);
                                    self.bodies[ic].apply_positional_impulse(-p, rb_w);
                                }
                            }
                        }
                        JointKind2D::Wheel {
                            suspension_stiffness,
                            range,
                            ..
                        } => {
                            let ra_w = self.bodies[ip].world_r_from_com_local(r_p);
                            let rb_w = self.bodies[ic].world_r_from_com_local(r_c);
                            let pa = self.bodies[ip].pos + ra_w;
                            let pb = self.bodies[ic].pos + rb_w;
                            let axis_w = self.bodies[ip].rot().rotate(rt.axis_parent).normalize_or_zero();
                            let perp_w = axis_w.perp();
                            let diff = pb - pa;

                            // Lock perpendicular to suspension axis
                            let off_perp = diff.dot(perp_w);
                            if off_perp.abs() > 1e-12 {
                                let w1 = self.bodies[ip].generalized_inv_mass(ra_w, perp_w);
                                let w2 = self.bodies[ic].generalized_inv_mass(rb_w, perp_w);
                                if w1 + w2 > 1e-15 {
                                    let p = perp_w * (off_perp / (w1 + w2));
                                    self.bodies[ip].apply_positional_impulse(p, ra_w);
                                    self.bodies[ic].apply_positional_impulse(-p, rb_w);
                                }
                            }

                            // Suspension spring along axis + travel limits
                            let s = diff.dot(axis_w);
                            let comp = 1.0 / suspension_stiffness.max(1e-3);
                            let w1 = self.bodies[ip].generalized_inv_mass(ra_w, axis_w);
                            let w2 = self.bodies[ic].generalized_inv_mass(rb_w, axis_w);
                            let denom = w1 + w2 + comp / (h * h);
                            if denom > 1e-15 {
                                let p = axis_w * (s / denom);
                                self.bodies[ip].apply_positional_impulse(p, ra_w);
                                self.bodies[ic].apply_positional_impulse(-p, rb_w);
                            }
                            if let Some((lo, hi)) = range {
                                let err = if s < lo {
                                    s - lo
                                } else if s > hi {
                                    s - hi
                                } else {
                                    0.0
                                };
                                if err.abs() > 1e-12 && w1 + w2 > 1e-15 {
                                    let p = axis_w * (err / (w1 + w2));
                                    self.bodies[ip].apply_positional_impulse(p, ra_w);
                                    self.bodies[ic].apply_positional_impulse(-p, rb_w);
                                }
                            }
                            // Optional torque-limited wheel spin motor
                            if let Some(JointDrive2D::Velocity { target_vel, max_torque }) = drives.get(&j.id) {
                                let cur_w = self.bodies[ic].omega - self.bodies[ip].omega;
                                let err = (cur_w - target_vel) * h;
                                let lim = if *max_torque > 0.0 { Some(*max_torque) } else { j.max_torque };
                                let tau = Self::solve_angular_error_clamped(
                                    &mut self.bodies,
                                    ip,
                                    ic,
                                    err,
                                    1e-4,
                                    h,
                                    lim,
                                );
                                peak_torques[ji] = peak_torques[ji].max(tau.abs());
                            }
                        }
                        JointKind2D::Distance { min, max, compliance } => {
                            let ra_w = self.bodies[ip].world_r_from_com_local(r_p);
                            let rb_w = self.bodies[ic].world_r_from_com_local(r_c);
                            let diff = (self.bodies[ip].pos + ra_w) - (self.bodies[ic].pos + rb_w);
                            let d = diff.length();
                            let err = if d < min {
                                d - min
                            } else if d > max {
                                d - max
                            } else {
                                0.0
                            };
                            if err.abs() > 1e-12 && d > 1e-12 {
                                let n = diff / d;
                                let w1 = self.bodies[ip].generalized_inv_mass(ra_w, n);
                                let w2 = self.bodies[ic].generalized_inv_mass(rb_w, n);
                                let denom = w1 + w2 + compliance / (h * h);
                                if denom > 1e-15 {
                                    let p = n * (-err / denom);
                                    self.bodies[ip].apply_positional_impulse(p, ra_w);
                                    self.bodies[ic].apply_positional_impulse(-p, rb_w);
                                }
                            }
                        }
                        JointKind2D::Spring { rest_len, stiffness, .. } => {
                            let ra_w = self.bodies[ip].world_r_from_com_local(r_p);
                            let rb_w = self.bodies[ic].world_r_from_com_local(r_c);
                            let diff = (self.bodies[ip].pos + ra_w) - (self.bodies[ic].pos + rb_w);
                            let d = diff.length();
                            let err = d - rest_len;
                            if err.abs() > 1e-12 && d > 1e-12 {
                                let n = diff / d;
                                let w1 = self.bodies[ip].generalized_inv_mass(ra_w, n);
                                let w2 = self.bodies[ic].generalized_inv_mass(rb_w, n);
                                let comp = 1.0 / stiffness.max(1e-3);
                                let denom = w1 + w2 + comp / (h * h);
                                if denom > 1e-15 {
                                    let p = n * (-err / denom);
                                    self.bodies[ip].apply_positional_impulse(p, ra_w);
                                    self.bodies[ic].apply_positional_impulse(-p, rb_w);
                                }
                            }
                        }
                    }
                }

                // 3b. Closed-loop equalities, gears, pistons
                for eq in &rig.equalities {
                    match eq {
                        EqualityConstraint2D::PinConnect {
                            link_a,
                            anchor_a,
                            link_b,
                            anchor_b,
                            compliance,
                            ..
                        } => {
                            let ra = *anchor_a - self.bodies[link_a.0].com_local;
                            let rb = *anchor_b - self.bodies[link_b.0].com_local;
                            Self::solve_positional_pin(
                                &mut self.bodies,
                                link_a.0,
                                ra,
                                link_b.0,
                                rb,
                                *compliance,
                                h,
                            );
                        }
                        EqualityConstraint2D::WeldConnect {
                            link_a,
                            anchor_a,
                            link_b,
                            anchor_b,
                            rel_angle,
                            compliance,
                            ..
                        } => {
                            let ra = *anchor_a - self.bodies[link_a.0].com_local;
                            let rb = *anchor_b - self.bodies[link_b.0].com_local;
                            Self::solve_positional_pin(
                                &mut self.bodies,
                                link_a.0,
                                ra,
                                link_b.0,
                                rb,
                                *compliance,
                                h,
                            );
                            let err = wrap_angle_pi(
                                self.bodies[link_b.0].angle - self.bodies[link_a.0].angle - *rel_angle,
                            );
                            Self::solve_angular_error(
                                &mut self.bodies,
                                link_a.0,
                                link_b.0,
                                err,
                                *compliance,
                                h,
                            );
                        }
                        EqualityConstraint2D::GearCouple {
                            master_joint,
                            slave_joint,
                            ratio,
                            phase_offset,
                            compliance,
                            ..
                        } => {
                            let jm = &rig.joints[master_joint.0];
                            let js = &rig.joints[slave_joint.0];
                            let rtm = &self.joint_rt[master_joint.0];
                            let rts = &self.joint_rt[slave_joint.0];
                            let wm = wrap_angle_pi(
                                self.bodies[jm.child.0].angle
                                    - self.bodies[jm.parent.0].angle
                                    - jm.rest_rel_angle,
                            );
                            let ang_m = rtm.unwrapped + wrap_angle_pi(wm - rtm.prev_wrapped);
                            let ws = wrap_angle_pi(
                                self.bodies[js.child.0].angle
                                    - self.bodies[js.parent.0].angle
                                    - js.rest_rel_angle,
                            );
                            let ang_s = rts.unwrapped + wrap_angle_pi(ws - rts.prev_wrapped);
                            let target_s = rts.initial_angle
                                + *ratio * (ang_m - rtm.initial_angle)
                                + *phase_offset;
                            let err = ang_s - target_s;
                            Self::solve_angular_error(
                                &mut self.bodies,
                                js.parent.0,
                                js.child.0,
                                err,
                                *compliance,
                                h,
                            );
                        }
                        EqualityConstraint2D::Piston {
                            base_link,
                            base_anchor,
                            target_link,
                            target_anchor,
                            stroke_range,
                            compliance,
                            ..
                        } => {
                            let ra_c = *base_anchor - self.bodies[base_link.0].com_local;
                            let rb_c = *target_anchor - self.bodies[target_link.0].com_local;
                            let ra_w = self.bodies[base_link.0].world_r_from_com_local(ra_c);
                            let rb_w = self.bodies[target_link.0].world_r_from_com_local(rb_c);
                            let diff = (self.bodies[base_link.0].pos + ra_w)
                                - (self.bodies[target_link.0].pos + rb_w);
                            let d = diff.length();
                            let err = if d < stroke_range.0 {
                                d - stroke_range.0
                            } else if d > stroke_range.1 {
                                d - stroke_range.1
                            } else {
                                0.0
                            };
                            if err.abs() > 1e-12 && d > 1e-12 {
                                let n = diff / d;
                                let w1 = self.bodies[base_link.0].generalized_inv_mass(ra_w, n);
                                let w2 = self.bodies[target_link.0].generalized_inv_mass(rb_w, n);
                                let denom = w1 + w2 + *compliance / (h * h);
                                if denom > 1e-15 {
                                    let p = n * (-err / denom);
                                    self.bodies[base_link.0].apply_positional_impulse(p, ra_w);
                                    self.bodies[target_link.0].apply_positional_impulse(-p, rb_w);
                                }
                            }
                        }
                    }
                }

                // 3c. Unilateral rigid contacts + static Coulomb friction
                let alpha_c = self.config.contact_compliance / (h * h);
                for ac in &mut active_contacts {
                    let ra_w = self.bodies[ac.link_a].world_r_from_com_local(ac.r_a_local);
                    let pa = self.bodies[ac.link_a].pos + ra_w;
                    let (pb, rb_w, w2) = if let Some(ib) = ac.link_b {
                        let rb = self.bodies[ib].world_r_from_com_local(ac.r_b_local);
                        let w = self.bodies[ib].generalized_inv_mass(rb, ac.normal);
                        (self.bodies[ib].pos + rb, rb, w)
                    } else {
                        (ac.world_b_static, Vec2::ZERO, 0.0)
                    };
                    let sep = (pa - pb).dot(ac.normal);
                    let pen = self.config.collision_margin - sep;
                    if pen <= 0.0 {
                        continue;
                    }
                    let w1 = self.bodies[ac.link_a].generalized_inv_mass(ra_w, ac.normal);
                    let denom = w1 + w2 + alpha_c;
                    if denom <= 1e-15 {
                        continue;
                    }
                    let dlambda = pen / denom;
                    ac.lambda_n += dlambda;
                    let pn = ac.normal * dlambda;
                    self.bodies[ac.link_a].apply_positional_impulse(pn, ra_w);
                    if let Some(ib) = ac.link_b {
                        self.bodies[ib].apply_positional_impulse(-pn, rb_w);
                    }

                    // Static Coulomb friction on tangential displacement since substep start
                    if ac.friction > 0.0 {
                        let prev_pa = self.bodies[ac.link_a].prev_pos
                            + Rot2::from_angle(self.bodies[ac.link_a].prev_angle)
                                .rotate(ac.r_a_local);
                        let cur_pa = self.bodies[ac.link_a].world_point_from_com_local(ac.r_a_local);
                        let dp_a = cur_pa - prev_pa;
                        let dp_b = if let Some(ib) = ac.link_b {
                            let prev_pb = self.bodies[ib].prev_pos
                                + Rot2::from_angle(self.bodies[ib].prev_angle)
                                    .rotate(ac.r_b_local);
                            let cur_pb = self.bodies[ib].world_point_from_com_local(ac.r_b_local);
                            cur_pb - prev_pb
                        } else {
                            Vec2::ZERO
                        };
                        let dp = dp_a - dp_b;
                        let tang = ac.normal.perp();
                        let slip = dp.dot(tang);
                        let wt1 = self.bodies[ac.link_a].generalized_inv_mass(ra_w, tang);
                        let wt2 = if let Some(ib) = ac.link_b {
                            self.bodies[ib].generalized_inv_mass(rb_w, tang)
                        } else {
                            0.0
                        };
                        if wt1 + wt2 > 1e-15 {
                            let dlambda_t = -slip / (wt1 + wt2);
                            let max_t = ac.friction * ac.lambda_n;
                            if dlambda_t.abs() <= max_t {
                                let pt = tang * dlambda_t;
                                self.bodies[ac.link_a].apply_positional_impulse(pt, ra_w);
                                if let Some(ib) = ac.link_b {
                                    self.bodies[ib].apply_positional_impulse(-pt, rb_w);
                                }
                            }
                        }
                    }
                }
            }

            // 4. Derive velocities from position/angle deltas (XPBD §3.3)
            let inv_h = 1.0 / h;
            let lin_damp = (1.0 - self.config.velocity_damping * h).clamp(0.0, 1.0);
            let ang_damp = (1.0 - self.config.angular_damping * h).clamp(0.0, 1.0);
            for b in &mut self.bodies {
                if b.inv_mass > 0.0 {
                    b.vel = (b.pos - b.prev_pos) * inv_h * lin_damp;
                    b.omega = (b.angle - b.prev_angle) * inv_h * ang_damp;
                } else {
                    b.vel = Vec2::ZERO;
                    b.omega = 0.0;
                }
            }

            // 5. Velocity-level restitution & dynamic Coulomb friction (Müller 2020 §3.5)
            let bounce_thresh = 2.0 * self.config.gravity.length() * h;
            for ac in &active_contacts {
                if ac.lambda_n <= 0.0 {
                    continue;
                }
                let ra_w = self.bodies[ac.link_a].world_r_from_com_local(ac.r_a_local);
                let va = self.bodies[ac.link_a].point_velocity(ra_w);
                let (rb_w, vb) = if let Some(ib) = ac.link_b {
                    let rb = self.bodies[ib].world_r_from_com_local(ac.r_b_local);
                    (rb, self.bodies[ib].point_velocity(rb))
                } else {
                    (Vec2::ZERO, Vec2::ZERO)
                };
                let v_rel = va - vb;
                let vn = v_rel.dot(ac.normal);
                let tang = ac.normal.perp();
                let vt = v_rel.dot(tang);

                // Dynamic friction impulse
                if ac.friction > 0.0 && vt.abs() > 1e-9 {
                    let wt1 = self.bodies[ac.link_a].generalized_inv_mass(ra_w, tang);
                    let wt2 = if let Some(ib) = ac.link_b {
                        self.bodies[ib].generalized_inv_mass(rb_w, tang)
                    } else {
                        0.0
                    };
                    if wt1 + wt2 > 1e-15 {
                        let fn_mag = ac.lambda_n / h;
                        let max_dv_t = (ac.friction * fn_mag * (wt1 + wt2)).min(vt.abs());
                        let jt = -vt.signum() * max_dv_t / (wt1 + wt2);
                        let imp = tang * jt;
                        self.bodies[ac.link_a].apply_velocity_impulse(imp, ra_w);
                        if let Some(ib) = ac.link_b {
                            self.bodies[ib].apply_velocity_impulse(-imp, rb_w);
                        }
                    }
                }

                // Restitution impulse along normal
                let e = if ac.pre_vn.abs() <= bounce_thresh {
                    0.0
                } else {
                    ac.restitution.clamp(0.0, 1.0)
                };
                let target_vn = (-e * ac.pre_vn).max(0.0);
                let dv_n = target_vn - vn;
                if dv_n > 1e-9 {
                    let wn1 = self.bodies[ac.link_a].generalized_inv_mass(ra_w, ac.normal);
                    let wn2 = if let Some(ib) = ac.link_b {
                        self.bodies[ib].generalized_inv_mass(rb_w, ac.normal)
                    } else {
                        0.0
                    };
                    if wn1 + wn2 > 1e-15 {
                        let jn = dv_n / (wn1 + wn2);
                        let imp = ac.normal * jn;
                        self.bodies[ac.link_a].apply_velocity_impulse(imp, ra_w);
                        if let Some(ib) = ac.link_b {
                            self.bodies[ib].apply_velocity_impulse(-imp, rb_w);
                        }
                    }
                }
            }

            // 6. Joint viscous damping & wheel suspension damping
            for j in &rig.joints {
                if j.damping <= 0.0 {
                    continue;
                }
                let ip = j.parent.0;
                let ic = j.child.0;
                let w1 = self.bodies[ip].inv_inertia;
                let w2 = self.bodies[ic].inv_inertia;
                if w1 + w2 > 1e-15 && matches!(j.kind, JointKind2D::Revolute { .. }) {
                    let rel_w = self.bodies[ic].omega - self.bodies[ip].omega;
                    let damp_frac = (j.damping * h).min(0.95);
                    let j_ang = -rel_w * damp_frac / (w1 + w2);
                    self.bodies[ip].omega -= j_ang * w1;
                    self.bodies[ic].omega += j_ang * w2;
                }
            }

            self.update_joint_angle_tracking(rig);
        }

        // Compute residuals and report
        let mut max_loop_residual_m = 0.0f64;
        let mut max_joint_anchor_error_m = 0.0f64;
        for (ji, j) in rig.joints.iter().enumerate() {
            if matches!(j.kind, JointKind2D::Fixed | JointKind2D::Revolute { .. } | JointKind2D::Weld { .. }) {
                let pa = self.bodies[j.parent.0].world_point_from_com_local(self.joint_rt[ji].r_parent_com);
                let pb = self.bodies[j.child.0].world_point_from_com_local(self.joint_rt[ji].r_child_com);
                let err = pa.distance(pb);
                max_joint_anchor_error_m = max_joint_anchor_error_m.max(err);
                if j.is_loop_closure {
                    max_loop_residual_m = max_loop_residual_m.max(err);
                }
            }
        }
        for eq in &rig.equalities {
            match eq {
                EqualityConstraint2D::PinConnect { link_a, anchor_a, link_b, anchor_b, .. }
                | EqualityConstraint2D::WeldConnect { link_a, anchor_a, link_b, anchor_b, .. } => {
                    let pa = self.bodies[link_a.0]
                        .world_point_from_com_local(*anchor_a - self.bodies[link_a.0].com_local);
                    let pb = self.bodies[link_b.0]
                        .world_point_from_com_local(*anchor_b - self.bodies[link_b.0].com_local);
                    max_loop_residual_m = max_loop_residual_m.max(pa.distance(pb));
                }
                _ => {}
            }
        }

        let joint_values: Vec<f64> = rig
            .joints
            .iter()
            .enumerate()
            .map(|(ji, j)| match j.kind {
                JointKind2D::Prismatic { .. } | JointKind2D::Wheel { .. } => {
                    let pa = self.bodies[j.parent.0]
                        .world_point_from_com_local(self.joint_rt[ji].r_parent_com);
                    let pb = self.bodies[j.child.0]
                        .world_point_from_com_local(self.joint_rt[ji].r_child_com);
                    let ax = self.bodies[j.parent.0]
                        .rot()
                        .rotate(self.joint_rt[ji].axis_parent)
                        .normalize_or_zero();
                    (pb - pa).dot(ax)
                }
                _ => self.joint_rt[ji].unwrapped,
            })
            .collect();

        let joint_torques_nm = rig
            .joints
            .iter()
            .enumerate()
            .map(|(ji, j)| (j.id, peak_torques[ji]))
            .collect();

        let _ = angle_diff;
        XpbdStepReport2D {
            max_loop_residual_m,
            max_joint_anchor_error_m,
            joint_values,
            joint_torques_nm,
            active_contacts: last_contact_count,
        }
    }
}
