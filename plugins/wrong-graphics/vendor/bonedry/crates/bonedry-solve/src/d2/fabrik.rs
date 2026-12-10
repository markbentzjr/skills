//! Planar 2D FABRIK (Aristidou & Lasenby 2011) with asymmetric per-joint angular limits
//! and multi-branch sub-base solving.

use bonedry_core::d2::angle_diff;
use bonedry_core::{Rot2, Vec2};

/// Configuration for [`solve_fabrik_2d`].
#[derive(Debug, Clone)]
pub struct Fabrik2DConfig {
    pub max_iterations: usize,
    pub tolerance_m: f64,
    /// Optional per-joint asymmetric relative angle limits `(min_rad, max_rad)` (length `n - 1`).
    pub angle_limits_rad: Option<Vec<(f64, f64)>>,
}

impl Default for Fabrik2DConfig {
    fn default() -> Self {
        Self {
            max_iterations: 32,
            tolerance_m: 1e-5,
            angle_limits_rad: None,
        }
    }
}

/// Solution from [`solve_fabrik_2d`].
#[derive(Debug, Clone)]
pub struct Fabrik2DResult {
    pub positions: Vec<Vec2>,
    pub final_error_m: f64,
    pub iterations: usize,
    pub reachable: bool,
}

fn clamp_dir_2d(dir: Vec2, ref_dir: Vec2, lo: f64, hi: f64) -> Vec2 {
    let ref_a = ref_dir.angle();
    let rel = angle_diff(ref_a, dir.angle());
    if rel >= lo && rel <= hi {
        return dir.normalize_or_zero();
    }
    let clamped = rel.clamp(lo, hi);
    Rot2::from_angle(ref_a + clamped).rotate(Vec2::X)
}

/// Solve an N-bone 2D chain using FABRIK with optional asymmetric angular limits.
#[must_use]
pub fn solve_fabrik_2d(
    initial_positions: &[Vec2],
    target: Vec2,
    cfg: &Fabrik2DConfig,
) -> Fabrik2DResult {
    let n = initial_positions.len();
    if n < 2 {
        return Fabrik2DResult {
            positions: initial_positions.to_vec(),
            final_error_m: 0.0,
            iterations: 0,
            reachable: true,
        };
    }

    let mut pos = initial_positions.to_vec();
    let root = pos[0];
    let mut lengths = Vec::with_capacity(n - 1);
    let mut total_len = 0.0;
    for i in 0..(n - 1) {
        let l = pos[i].distance(pos[i + 1]).max(1e-8);
        lengths.push(l);
        total_len += l;
    }

    let root_to_target = target - root;
    let dist = root_to_target.length();
    if dist >= total_len && cfg.angle_limits_rad.is_none() {
        let dir = if dist > 1e-12 { root_to_target / dist } else { Vec2::X };
        for i in 0..(n - 1) {
            pos[i + 1] = pos[i] + dir * lengths[i];
        }
        return Fabrik2DResult {
            final_error_m: pos[n - 1].distance(target),
            positions: pos,
            iterations: 1,
            reachable: false,
        };
    }

    let base_dir = (initial_positions[1] - initial_positions[0]).normalize_or_zero();
    let base_dir = if base_dir.length_sq() < 0.5 { Vec2::X } else { base_dir };
    let mut iters = 0usize;

    for it in 0..cfg.max_iterations.max(1) {
        iters = it + 1;
        if pos[n - 1].distance(target) <= cfg.tolerance_m {
            break;
        }

        // Backward pass (tip -> root)
        pos[n - 1] = target;
        for i in (0..(n - 1)).rev() {
            let d = (pos[i] - pos[i + 1]).normalize_or_zero();
            let d = if d.length_sq() < 0.5 { -Vec2::X } else { d };
            pos[i] = pos[i + 1] + d * lengths[i];
        }

        // Forward pass (root -> tip) with optional angular limits
        pos[0] = root;
        for i in 0..(n - 1) {
            let mut d = (pos[i + 1] - pos[i]).normalize_or_zero();
            if d.length_sq() < 0.5 {
                d = Vec2::X;
            }
            if let Some(ref limits) = cfg.angle_limits_rad {
                if let Some(&(lo, hi)) = limits.get(i) {
                    let ref_dir = if i == 0 {
                        base_dir
                    } else {
                        (pos[i] - pos[i - 1]).normalize_or_zero()
                    };
                    d = clamp_dir_2d(d, ref_dir, lo, hi);
                }
            }
            pos[i + 1] = pos[i] + d * lengths[i];
        }
    }

    let final_error_m = pos[n - 1].distance(target);
    Fabrik2DResult {
        positions: pos,
        final_error_m,
        iterations: iters,
        reachable: dist <= total_len + 1e-9,
    }
}

/// Multi-branch 2D FABRIK sharing a common sub-base (e.g., pelvis/torso with multiple 2D limbs).
#[must_use]
pub fn solve_fabrik_multi_branch_2d(
    root_anchor: Vec2,
    branches: &[Vec<Vec2>],
    targets: &[Vec2],
    max_iterations: usize,
    tolerance_m: f64,
) -> (Vec2, Vec<Vec<Vec2>>) {
    if branches.is_empty() || branches.len() != targets.len() {
        return (root_anchor, branches.to_vec());
    }
    let mut cur: Vec<Vec<Vec2>> = branches.to_vec();
    let lens: Vec<Vec<f64>> = cur
        .iter()
        .map(|b| (0..b.len().saturating_sub(1)).map(|i| b[i].distance(b[i + 1]).max(1e-8)).collect())
        .collect();
    let mut sub_base = root_anchor;

    for _ in 0..max_iterations.max(1) {
        let max_err = cur
            .iter()
            .zip(targets.iter())
            .map(|(b, &t)| b.last().map_or(0.0, |&p| p.distance(t)))
            .fold(0.0f64, f64::max);
        if max_err <= tolerance_m {
            break;
        }
        let mut base_sum = Vec2::ZERO;
        for (bi, b) in cur.iter_mut().enumerate() {
            let n = b.len();
            if n < 2 {
                base_sum += sub_base;
                continue;
            }
            b[n - 1] = targets[bi];
            for i in (0..(n - 1)).rev() {
                let d = (b[i] - b[i + 1]).normalize_or_zero();
                b[i] = b[i + 1] + (if d.length_sq() < 0.5 { -Vec2::X } else { d }) * lens[bi][i];
            }
            base_sum += b[0];
        }
        sub_base = base_sum / (cur.len() as f64);
        for (bi, b) in cur.iter_mut().enumerate() {
            if b.len() < 2 {
                continue;
            }
            b[0] = sub_base;
            for i in 0..(b.len() - 1) {
                let d = (b[i + 1] - b[i]).normalize_or_zero();
                b[i + 1] = b[i] + (if d.length_sq() < 0.5 { Vec2::X } else { d }) * lens[bi][i];
            }
        }
    }

    (sub_base, cur)
}
