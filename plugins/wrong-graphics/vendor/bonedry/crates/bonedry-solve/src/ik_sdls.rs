use crate::collision::ColliderSet;
use crate::fk::evaluate_fk_chain;
use bonedry_core::{DMat, JointId, JointKind, LinkId, RigGraph, Transform, Vec3};
use std::collections::HashSet;
use std::f64::consts::FRAC_PI_4;

#[derive(Debug, Clone)]
pub struct EffectorTarget {
    pub link_id: LinkId,
    /// Effector point in `link_id`'s local coordinates.
    pub local_tip: Vec3,
    pub target_world: Vec3,
    pub weight: f64,
}

#[derive(Debug, Clone)]
pub struct SecondaryTask {
    /// Preferred joint rest configuration `theta_rest` (same length as `rig.joints`).
    pub rest_angles: Vec<f64>,
    pub gain: f64,
}

#[derive(Debug, Clone)]
pub struct SdlsConfig {
    pub max_iterations: usize,
    pub tolerance_m: f64,
    /// Per-mode & total max angular step in radians (Buss & Kim default: pi/4).
    pub gamma_max: f64,
    /// Damping factor for null-space pseudoinverse projection.
    pub nullspace_lambda: f64,
    /// Enable active GJK/EPA self-collision & obstacle barrier avoidance during IK solves.
    pub avoid_collisions: bool,
    /// Minimum surface clearance in meters when `avoid_collisions` is enabled.
    pub collision_margin: f64,
}

impl Default for SdlsConfig {
    fn default() -> Self {
        Self {
            max_iterations: 60,
            tolerance_m: 1e-5,
            gamma_max: FRAC_PI_4,
            nullspace_lambda: 0.05,
            avoid_collisions: false,
            collision_margin: 0.004,
        }
    }
}

#[derive(Debug, Clone)]
pub struct SdlsResult {
    pub joint_values: Vec<f64>,
    pub link_transforms: Vec<Transform>,
    pub final_error_m: f64,
    pub iterations: usize,
    pub converged: bool,
}

fn ancestor_joints_of_link(rig: &RigGraph, target_link: LinkId) -> HashSet<JointId> {
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_edge = vec![None; rig.links.len()];
    for jid in tree_joints {
        let j = &rig.joints[jid.0];
        parent_edge[j.child.0] = Some((j.parent, jid));
    }
    let mut set = HashSet::new();
    let mut cur = target_link;
    let mut guard = 0;
    while let Some((p, jid)) = parent_edge[cur.0] {
        set.insert(jid);
        cur = p;
        guard += 1;
        if guard > rig.links.len() {
            break;
        }
    }
    set
}

fn clamp_max_abs_rot(v: &mut [f64], is_rotational: &[bool], limit: f64) {
    let mut max_abs = 0.0f64;
    for (i, &val) in v.iter().enumerate() {
        if is_rotational[i] {
            max_abs = max_abs.max(val.abs());
        }
    }
    if max_abs > limit && max_abs > 1e-15 {
        let scale = limit / max_abs;
        for (i, val) in v.iter_mut().enumerate() {
            if is_rotational[i] {
                *val *= scale;
            }
        }
    }
}

/// Buss & Kim (2005) Selectively Damped Least Squares (SDLS) Jacobian IK with
/// Nakamura & Hanafusa (1986) multi-priority null-space task stacking.
pub fn solve_sdls_ik(
    rig: &RigGraph,
    initial_joint_values: &[f64],
    targets: &[EffectorTarget],
    secondary: Option<&SecondaryTask>,
    config: &SdlsConfig,
) -> SdlsResult {
    // Collect active movable tree DOFs (hinge & slider).
    let (tree_joints, _) = rig.partition_spanning_tree();
    let active_joints: Vec<JointId> = tree_joints
        .into_iter()
        .filter(|jid| {
            matches!(
                rig.joints[jid.0].kind,
                JointKind::Hinge { .. } | JointKind::Slider { .. }
            )
        })
        .collect();

    let mut q = vec![0.0; rig.joints.len()];
    for (i, &v) in initial_joint_values.iter().enumerate().take(q.len()) {
        q[i] = v;
    }

    if active_joints.is_empty() || targets.is_empty() {
        let transforms = evaluate_fk_chain(rig, &q);
        return SdlsResult {
            joint_values: q,
            link_transforms: transforms,
            final_error_m: 0.0,
            iterations: 0,
            converged: true,
        };
    }

    let n = active_joints.len();
    let k = targets.len();
    let m = 3 * k;

    let (colliders, mut col_scratch, all_link_ancestors) = if config.avoid_collisions {
        let cs = ColliderSet::from_rig(rig);
        let sc = cs.make_scratch();
        let anc: Vec<HashSet<JointId>> = (0..rig.links.len())
            .map(|li| ancestor_joints_of_link(rig, LinkId(li)))
            .collect();
        (Some(cs), Some(sc), Some(anc))
    } else {
        (None, None, None)
    };

    let is_rotational: Vec<bool> = active_joints
        .iter()
        .map(|jid| matches!(rig.joints[jid.0].kind, JointKind::Hinge { .. }))
        .collect();
    let ancestors: Vec<HashSet<JointId>> = targets
        .iter()
        .map(|t| ancestor_joints_of_link(rig, t.link_id))
        .collect();

    let mut iters_done = 0;

    for iter in 0..config.max_iterations {
        iters_done = iter + 1;
        let transforms = evaluate_fk_chain(rig, &q);

        // 1. Compute task error vector e (3k) and geometric Jacobian J (3k x n).
        let mut e = vec![0.0; m];
        let mut max_err = 0.0f64;
        let mut j_mat = DMat::zeros(m, n);

        for (ell, target) in targets.iter().enumerate() {
            let s_ell = transforms[target.link_id.0].transform_point(target.local_tip);
            let err_v = target.target_world - s_ell;
            let dist = err_v.length();
            max_err = max_err.max(dist);

            // Clamp step error per effector to keep linear approximation well-behaved.
            let w = target.weight.max(1e-6);
            let clamped = if dist > 0.5 { err_v * (0.5 / dist) } else { err_v } * w;
            e[3 * ell] = clamped.x;
            e[3 * ell + 1] = clamped.y;
            e[3 * ell + 2] = clamped.z;

            for (col, &jid) in active_joints.iter().enumerate() {
                if !ancestors[ell].contains(&jid) {
                    continue;
                }
                let j = &rig.joints[jid.0];
                let p_tf = &transforms[j.parent.0];
                let a_j = p_tf.transform_dir(j.axis_parent).normalize_or_zero();
                let col_vec = match j.kind {
                    JointKind::Hinge { .. } => {
                        let p_j = p_tf.transform_point(j.anchor_parent);
                        a_j.cross(s_ell - p_j) * w
                    }
                    JointKind::Slider { .. } => a_j * w,
                    _ => Vec3::ZERO,
                };
                j_mat.set(3 * ell, col, col_vec.x);
                j_mat.set(3 * ell + 1, col, col_vec.y);
                j_mat.set(3 * ell + 2, col, col_vec.z);
            }
        }

        let final_err = max_err;
        if max_err <= config.tolerance_m {
            // If a secondary task is active and we converged primary, still allow one nullspace step.
            if secondary.is_none() || iter > 4 {
                return SdlsResult {
                    joint_values: q,
                    link_transforms: transforms,
                    final_error_m: final_err,
                    iterations: iters_done,
                    converged: true,
                };
            }
        }

        // 2-4. Active-set SDLS + exact SVD orthogonal null-space stacking:
        // If a joint is already at a box limit and the step pushes further into the wall,
        // deactivate its Jacobian column and re-solve so remaining free DOFs absorb the error.
        let mut active_mask = vec![true; n];
        let mut dq_total = vec![0.0; n];

        for _active_pass in 0..=n {
            let mut j_eff = j_mat.clone();
            for col in 0..n {
                if !active_mask[col] {
                    for row in 0..m {
                        j_eff.set(row, col, 0.0);
                    }
                }
            }

            let svd = j_eff.svd_thin();
            let r = svd.s.len();

            let mut dq_primary = vec![0.0; n];
            for i in 0..r {
                let sigma_i = svd.s[i];
                if sigma_i < 1e-8 {
                    continue;
                }
                let mut alpha_i = 0.0;
                for row in 0..m {
                    alpha_i += svd.u.get(row, i) * e[row];
                }
                let mut n_i = 0.0;
                for ell in 0..k {
                    let ux = svd.u.get(3 * ell, i);
                    let uy = svd.u.get(3 * ell + 1, i);
                    let uz = svd.u.get(3 * ell + 2, i);
                    n_i += (ux * ux + uy * uy + uz * uz).sqrt();
                }
                let mut m_i = 0.0;
                for ell in 0..k {
                    for j_col in 0..n {
                        let vji = svd.v.get(j_col, i).abs();
                        if vji < 1e-14 {
                            continue;
                        }
                        let jx = j_eff.get(3 * ell, j_col);
                        let jy = j_eff.get(3 * ell + 1, j_col);
                        let jz = j_eff.get(3 * ell + 2, j_col);
                        m_i += vji * (jx * jx + jy * jy + jz * jz).sqrt();
                    }
                }
                m_i /= sigma_i;

                let ratio = if m_i > 1e-12 { (n_i / m_i).min(1.0) } else { 1.0 };
                let gamma_i = ratio * config.gamma_max;

                let mut phi_i = vec![0.0; n];
                let coeff = alpha_i / sigma_i;
                for j_col in 0..n {
                    phi_i[j_col] = coeff * svd.v.get(j_col, i);
                }
                clamp_max_abs_rot(&mut phi_i, &is_rotational, gamma_i);
                for j_col in 0..n {
                    dq_primary[j_col] += phi_i[j_col];
                }
            }
            clamp_max_abs_rot(&mut dq_primary, &is_rotational, config.gamma_max);
            // Soft linear step cap for prismatic DOFs to preserve linear Jacobian validity
            for col in 0..n {
                if !is_rotational[col] {
                    dq_primary[col] = dq_primary[col].clamp(-0.25, 0.25);
                }
            }

            dq_total = dq_primary.clone();
            if let Some(sec) = secondary {
                let s_max = svd.s.first().copied().unwrap_or(0.0);
                let s_thresh = (1e-4 * s_max).max(1e-8);
                let mut p1 = DMat::identity(n);
                for col in 0..n {
                    if !active_mask[col] {
                        p1.set(col, col, 0.0);
                    }
                }
                for i in 0..r {
                    if svd.s[i] > s_thresh {
                        for row in 0..n {
                            let vr = svd.v.get(row, i);
                            for col in 0..n {
                                let cur = p1.get(row, col);
                                p1.set(row, col, cur - vr * svd.v.get(col, i));
                            }
                        }
                    }
                }
                let mut e2 = vec![0.0; n];
                for (col, &jid) in active_joints.iter().enumerate() {
                    if active_mask[col] {
                        let rest = sec.rest_angles.get(jid.0).copied().unwrap_or(0.0);
                        e2[col] = sec.gain * (rest - q[jid.0]) - dq_primary[col];
                    }
                }
                let mut dq_null = p1.mul_vec(&e2);
                let null_cap = if max_err < 1e-3 {
                    0.02 * config.gamma_max
                } else {
                    0.15 * config.gamma_max
                };
                clamp_max_abs_rot(&mut dq_null, &is_rotational, null_cap);
                for col in 0..n {
                    if active_mask[col] {
                        dq_total[col] += dq_null[col];
                    }
                }
            }

            // Check if any currently active joint is pushing strictly into an already-hit box wall
            let mut newly_blocked = false;
            for (col, &jid) in active_joints.iter().enumerate() {
                if !active_mask[col] {
                    continue;
                }
                match rig.joints[jid.0].kind {
                    JointKind::Hinge { range: Some((lo, hi)), .. }
                    | JointKind::Slider { range: Some((lo, hi)), .. } => {
                        if (q[jid.0] <= lo + 1e-7 && dq_total[col] < -1e-9)
                            || (q[jid.0] >= hi - 1e-7 && dq_total[col] > 1e-9)
                        {
                            active_mask[col] = false;
                            newly_blocked = true;
                        }
                    }
                    _ => {}
                }
            }
            if !newly_blocked {
                break;
            }
        }

        // Exact collinear straight-arm singularity escape: if primary error is still large
        // but all free DOFs produced ~0 motion, apply a tiny symmetry-breaking bend.
        let step_norm_sq: f64 = dq_total.iter().map(|v| v * v).sum();
        if max_err > 1e-3 && step_norm_sq < 1e-10 {
            for (col, &jid) in active_joints.iter().enumerate() {
                if is_rotational[col] {
                    let nudge = if col % 2 == 0 { 0.08 } else { -0.08 };
                    dq_total[col] = nudge;
                    let _ = jid;
                }
            }
        }

        // 4b. Active GJK/EPA self-collision & obstacle repulsive projection inside SDLS IK
        if let (Some(ref cs), Some(ref mut sc), Some(ref link_anc)) =
            (&colliders, &mut col_scratch, &all_link_ancestors)
        {
            cs.detect_contacts_into(&transforms, config.collision_margin, sc);
            for c in &sc.contacts {
                let viol = config.collision_margin - c.signed_dist;
                if viol <= 1e-7 {
                    continue;
                }
                let mut g = vec![0.0f64; n];
                let mut g_norm2 = 0.0f64;
                for (col, &jid) in active_joints.iter().enumerate() {
                    let moves_a = link_anc[c.link_a.0].contains(&jid);
                    let moves_b = link_anc[c.link_b.0].contains(&jid);
                    if moves_a == moves_b {
                        continue;
                    }
                    let j = &rig.joints[jid.0];
                    let p_tf = transforms[j.parent.0];
                    let axis_w = p_tf.transform_dir(j.axis_parent).normalize_or_zero();
                    let anchor_w = p_tf.transform_point(j.anchor_parent);
                    let is_slider = matches!(j.kind, JointKind::Slider { .. });
                    let dp_dq = if moves_b {
                        if is_slider { axis_w } else { axis_w.cross(c.point_b - anchor_w) }
                    } else if is_slider {
                        -axis_w
                    } else {
                        -axis_w.cross(c.point_a - anchor_w)
                    };
                    let grad = dp_dq.dot(c.normal);
                    g[col] = grad;
                    g_norm2 += grad * grad;
                }
                if g_norm2 > 1e-12 {
                    // Cancel any inward-penetrating velocity component along the contact normal
                    let proj_in: f64 = (0..n).map(|i| dq_total[i] * g[i]).sum();
                    if proj_in < 0.0 {
                        let cancel = -proj_in / (g_norm2 + 1e-6);
                        for i in 0..n {
                            dq_total[i] += cancel * g[i];
                        }
                    }
                    // Add smooth repulsive clearance push
                    let push = (viol * 0.85) / (g_norm2 + 1e-4);
                    for i in 0..n {
                        dq_total[i] += push * g[i];
                    }
                }
            }
        }

        // 5. Apply joint updates and clamp to box limits
        for (col, &jid) in active_joints.iter().enumerate() {
            q[jid.0] += dq_total[col];
            match rig.joints[jid.0].kind {
                JointKind::Hinge { range: Some((lo, hi)), .. }
                | JointKind::Slider { range: Some((lo, hi)), .. } => {
                    q[jid.0] = q[jid.0].clamp(lo, hi);
                }
                _ => {}
            }
        }
    }

    let transforms = evaluate_fk_chain(rig, &q);
    let final_err = targets
        .iter()
        .map(|t| {
            let s = transforms[t.link_id.0].transform_point(t.local_tip);
            (t.target_world - s).length()
        })
        .fold(0.0f64, f64::max);

    SdlsResult {
        joint_values: q,
        link_transforms: transforms,
        final_error_m: final_err,
        iterations: iters_done,
        converged: final_err <= config.tolerance_m,
    }
}
