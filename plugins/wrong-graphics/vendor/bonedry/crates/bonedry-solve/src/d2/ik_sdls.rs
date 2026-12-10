//! 2D Buss & Kim Selectively Damped Least Squares (SDLS) Jacobian IK with
//! exact SVD orthogonal null-space posture stacking and active box joint limits.

use crate::d2::fk::{active_chain_dofs_2d, evaluate_fk_2d};
use bonedry_core::{DMat, JointId, LinkId, Rig2D, Transform2D, Vec2};
use std::collections::HashMap;

/// Target point attached in link-local space for 2D SDLS IK.
#[derive(Debug, Clone)]
pub struct EffectorTarget2D {
    pub link: LinkId,
    pub tip_local: Vec2,
    pub target_world: Vec2,
    pub weight: f64,
}

/// Configuration for [`solve_sdls_ik_2d`].
#[derive(Debug, Clone)]
pub struct Sdls2DConfig {
    pub max_iterations: usize,
    pub tolerance_m: f64,
    pub max_step_rad: f64,
    pub damping: f64,
    pub posture_weight: f64,
}

impl Default for Sdls2DConfig {
    fn default() -> Self {
        Self {
            max_iterations: 48,
            tolerance_m: 1e-4,
            max_step_rad: 0.45,
            damping: 0.02,
            posture_weight: 0.04,
        }
    }
}

/// Solution returned by [`solve_sdls_ik_2d`].
#[derive(Debug, Clone)]
pub struct Sdls2DResult {
    pub joint_values: HashMap<JointId, f64>,
    pub poses: Vec<Transform2D>,
    pub final_error_m: f64,
    pub iterations: usize,
}

/// Solve multi-effector 2D IK for arbitrary Revolute + Prismatic chains via Buss & Kim SDLS
/// with exact SVD null-space posture regularization and box joint limits.
#[must_use]
pub fn solve_sdls_ik_2d(
    rig: &Rig2D,
    root_pose: Option<Transform2D>,
    initial_q: &HashMap<JointId, f64>,
    targets: &[EffectorTarget2D],
    cfg: &Sdls2DConfig,
) -> Sdls2DResult {
    let mut q_map = initial_q.clone();
    if targets.is_empty() {
        let poses = evaluate_fk_2d(rig, root_pose, &q_map);
        return Sdls2DResult {
            joint_values: q_map,
            poses,
            final_error_m: 0.0,
            iterations: 0,
        };
    }

    // Collect union of all active DOFs across target chains
    let mut dofs = Vec::new();
    let mut seen = Vec::new();
    for t in targets {
        for d in active_chain_dofs_2d(rig, t.link) {
            if !seen.contains(&d.joint_id) {
                seen.push(d.joint_id);
                dofs.push(d);
            }
        }
    }

    let n_dof = dofs.len();
    let m_rows = targets.len() * 2;
    if n_dof == 0 {
        let poses = evaluate_fk_2d(rig, root_pose, &q_map);
        let err = targets
            .iter()
            .map(|t| poses[t.link.0].transform_point(t.tip_local).distance(t.target_world))
            .fold(0.0f64, f64::max);
        return Sdls2DResult {
            joint_values: q_map,
            poses,
            final_error_m: err,
            iterations: 0,
        };
    }

    // Precompute ancestor membership per target so Jacobian entries are exact
    let target_ancestors: Vec<Vec<JointId>> = targets
        .iter()
        .map(|t| active_chain_dofs_2d(rig, t.link).into_iter().map(|d| d.joint_id).collect())
        .collect();

    let mut iters = 0usize;

    for it in 0..cfg.max_iterations.max(1) {
        iters = it + 1;
        let poses = evaluate_fk_2d(rig, root_pose, &q_map);

        let mut e = vec![0.0f64; m_rows];
        let mut iter_err = 0.0f64;
        for (ti, t) in targets.iter().enumerate() {
            let cur = poses[t.link.0].transform_point(t.tip_local);
            let diff = t.target_world - cur;
            let dist = diff.length();
            iter_err = iter_err.max(dist);
            // Clamp step vector per SDLS
            let max_e = 0.35;
            let clamped = if dist > max_e { diff * (max_e / dist) } else { diff };
            e[2 * ti] = clamped.x * t.weight;
            e[2 * ti + 1] = clamped.y * t.weight;
        }
        if iter_err <= cfg.tolerance_m {
            break;
        }

        // Assemble 2D analytical Jacobian J (m_rows x n_dof)
        let mut jac = DMat::zeros(m_rows, n_dof);
        for (ti, t) in targets.iter().enumerate() {
            let tip_w = poses[t.link.0].transform_point(t.tip_local);
            for (ci, dof) in dofs.iter().enumerate() {
                if !target_ancestors[ti].contains(&dof.joint_id) {
                    continue;
                }
                let j = &rig.joints[dof.joint_id.0];
                let p_pose = poses[j.parent.0];
                let col_v = if dof.is_prismatic {
                    p_pose.rot.rotate(j.axis_parent).normalize_or_zero()
                } else {
                    let anchor_w = p_pose.transform_point(j.anchor_parent);
                    let r = tip_w - anchor_w;
                    Vec2::new(-r.y, r.x)
                };
                jac.set(2 * ti, ci, col_v.x * t.weight);
                jac.set(2 * ti + 1, ci, col_v.y * t.weight);
            }
        }

        // Thin SVD of J = U * diag(s) * V^T
        let svd = jac.svd_thin();
        let rank = svd.s.len();
        let mut dq = vec![0.0f64; n_dof];

        // Selectively damped contribution per singular mode
        for k in 0..rank {
            let sigma = svd.s[k];
            if sigma < 1e-9 {
                continue;
            }
            let mut alpha_k = 0.0;
            for (r, &er) in e.iter().enumerate().take(m_rows) {
                alpha_k += svd.u.get(r, k) * er;
            }
            let damped_inv = sigma / (sigma * sigma + cfg.damping * cfg.damping);
            let mut mode_dq = vec![0.0f64; n_dof];
            let mut max_c = 0.0f64;
            for (c, mdq) in mode_dq.iter_mut().enumerate().take(n_dof) {
                let v_ck = svd.v.get(c, k);
                *mdq = damped_inv * alpha_k * v_ck;
                max_c = max_c.max(mdq.abs());
            }
            let clamp_scale = if max_c > cfg.max_step_rad {
                cfg.max_step_rad / max_c
            } else {
                1.0
            };
            for (dq_c, &mdq_c) in dq.iter_mut().zip(mode_dq.iter()) {
                *dq_c += mdq_c * clamp_scale;
            }
        }

        // Orthogonal null-space posture pull toward rest angle 0 (`P_null = I - sum_{s>eps} v_k v_k^T`)
        if cfg.posture_weight > 0.0 {
            let mut z: Vec<f64> = dofs
                .iter()
                .map(|d| -cfg.posture_weight * q_map.get(&d.joint_id).copied().unwrap_or(0.0))
                .collect();
            for k in 0..rank {
                if svd.s[k] < 1e-6 {
                    continue;
                }
                let mut dot = 0.0;
                for (c, &zc) in z.iter().enumerate().take(n_dof) {
                    dot += svd.v.get(c, k) * zc;
                }
                for (c, zc) in z.iter_mut().enumerate().take(n_dof) {
                    *zc -= dot * svd.v.get(c, k);
                }
            }
            for (dq_c, &zc) in dq.iter_mut().zip(z.iter()) {
                *dq_c += zc;
            }
        }

        // Apply clamped joint update
        let max_dq = dq.iter().map(|v| v.abs()).fold(0.0f64, f64::max);
        let step_scale = if max_dq > cfg.max_step_rad {
            cfg.max_step_rad / max_dq
        } else {
            1.0
        };
        for (c, dof) in dofs.iter().enumerate() {
            let cur = q_map.get(&dof.joint_id).copied().unwrap_or(0.0);
            let mut next = cur + dq[c] * step_scale;
            if let Some((lo, hi)) = dof.range {
                next = next.clamp(lo, hi);
            }
            q_map.insert(dof.joint_id, next);
        }
    }

    let poses = evaluate_fk_2d(rig, root_pose, &q_map);
    let final_err = targets
        .iter()
        .map(|t| poses[t.link.0].transform_point(t.tip_local).distance(t.target_world))
        .fold(0.0f64, f64::max);

    Sdls2DResult {
        joint_values: q_map,
        poses,
        final_error_m: final_err,
        iterations: iters,
    }
}
