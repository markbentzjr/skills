use bonedry_core::{Quat, Vec3};

#[derive(Debug, Clone)]
pub struct FabrikConfig {
    pub max_iterations: usize,
    pub tolerance_m: f64,
    /// Optional per-joint maximum cone half-angle in radians (length `positions.len() - 1`).
    pub cone_limits_rad: Option<Vec<f64>>,
}

impl Default for FabrikConfig {
    fn default() -> Self {
        Self { max_iterations: 32, tolerance_m: 1e-5, cone_limits_rad: None }
    }
}

#[derive(Debug, Clone)]
pub struct FabrikResult {
    pub positions: Vec<Vec3>,
    pub final_error_m: f64,
    pub iterations: usize,
    pub reachable: bool,
}

/// Clamp unit vector `dir` inside a circular cone of half-angle `max_angle` around `ref_dir`.
fn clamp_to_cone(dir: Vec3, ref_dir: Vec3, max_angle: f64) -> Vec3 {
    let d = dir.normalize_or_zero();
    let r = ref_dir.normalize_or_zero();
    if d.length_sq() < 0.5 || r.length_sq() < 0.5 {
        return d;
    }
    let cos_a = d.dot(r).clamp(-1.0, 1.0);
    let ang = cos_a.acos();
    if ang <= max_angle {
        return d;
    }
    let axis = r.cross(d).normalize_or_zero();
    if axis.length_sq() < 0.5 {
        return Quat::from_axis_angle(r.any_orthogonal(), max_angle).rotate_vec3(r);
    }
    Quat::from_axis_angle(axis, max_angle).rotate_vec3(r).normalize_or_zero()
}

/// Aristidou & Lasenby (2011, 2015) FABRIK inverse kinematics with optional rotational cone limits.
pub fn solve_fabrik_chain(
    initial_positions: &[Vec3],
    target: Vec3,
    cfg: &FabrikConfig,
) -> FabrikResult {
    let n = initial_positions.len();
    if n < 2 {
        return FabrikResult {
            positions: initial_positions.to_vec(),
            final_error_m: 0.0,
            iterations: 0,
            reachable: true,
        };
    }

    let mut pos = initial_positions.to_vec();
    let root = pos[0];
    let mut lengths = Vec::with_capacity(n - 1);
    let mut total_len = 0.0f64;
    for i in 0..(n - 1) {
        let l = (pos[i + 1] - pos[i]).length().max(1e-8);
        lengths.push(l);
        total_len += l;
    }

    let root_to_target = target - root;
    let dist = root_to_target.length();
    if dist >= total_len && cfg.cone_limits_rad.is_none() {
        // Target beyond reach: stretch cleanly along root -> target
        let dir = if dist > 1e-12 { root_to_target / dist } else { Vec3::X };
        for i in 0..(n - 1) {
            pos[i + 1] = pos[i] + dir * lengths[i];
        }
        return FabrikResult {
            final_error_m: (pos[n - 1] - target).length(),
            positions: pos,
            iterations: 1,
            reachable: false,
        };
    }

    let base_dir = (initial_positions[1] - initial_positions[0]).normalize_or_zero();
    let mut iters = 0;

    for it in 0..cfg.max_iterations {
        iters = it + 1;
        if (pos[n - 1] - target).length() <= cfg.tolerance_m {
            break;
        }

        // 1. Backward reaching pass (end-effector -> root)
        pos[n - 1] = target;
        for i in (0..(n - 1)).rev() {
            let dir = (pos[i] - pos[i + 1]).normalize_or_zero();
            let dir = if dir.length_sq() < 0.5 { -Vec3::Z } else { dir };
            pos[i] = pos[i + 1] + dir * lengths[i];
        }

        // 2. Forward reaching pass (root -> end-effector) with optional rotational cone limits
        pos[0] = root;
        for i in 0..(n - 1) {
            let mut dir = (pos[i + 1] - pos[i]).normalize_or_zero();
            if dir.length_sq() < 0.5 {
                dir = Vec3::Z;
            }
            if let Some(ref cones) = cfg.cone_limits_rad {
                if let Some(&max_ang) = cones.get(i) {
                    let ref_dir = if i == 0 {
                        base_dir
                    } else {
                        (pos[i] - pos[i - 1]).normalize_or_zero()
                    };
                    dir = clamp_to_cone(dir, ref_dir, max_ang);
                }
            }
            pos[i + 1] = pos[i] + dir * lengths[i];
        }
    }

    let final_error_m = (pos[n - 1] - target).length();
    FabrikResult {
        positions: pos,
        final_error_m,
        iterations: iters,
        reachable: dist <= total_len + 1e-9,
    }
}

/// Multi-effector branching FABRIK sharing a single sub-base (e.g., torso/pelvis with multiple limbs).
/// Each branch starts at the shared sub-base position `branches[b][0]`.
pub fn solve_fabrik_multi_branch(
    root_anchor: Vec3,
    branches: &[Vec<Vec3>],
    targets: &[Vec3],
    max_iterations: usize,
    tolerance_m: f64,
) -> (Vec3, Vec<Vec<Vec3>>) {
    if branches.is_empty() || branches.len() != targets.len() {
        return (root_anchor, branches.to_vec());
    }
    let mut cur: Vec<Vec<Vec3>> = branches.to_vec();
    let branch_lens: Vec<Vec<f64>> = cur
        .iter()
        .map(|b| {
            (0..b.len().saturating_sub(1))
                .map(|i| (b[i + 1] - b[i]).length().max(1e-8))
                .collect()
        })
        .collect();

    let mut sub_base = root_anchor;
    for _ in 0..max_iterations.max(1) {
        let max_err = cur
            .iter()
            .zip(targets.iter())
            .map(|(b, &t)| (b[b.len() - 1] - t).length())
            .fold(0.0f64, f64::max);
        if max_err <= tolerance_m {
            break;
        }

        // Backward sweep on each branch -> collect candidate sub-base positions
        let mut base_sum = root_anchor; // include anchor pull so sub-base doesn't drift wildly
        for (bi, branch) in cur.iter_mut().enumerate() {
            let m = branch.len();
            if m < 2 {
                continue;
            }
            branch[m - 1] = targets[bi];
            for i in (0..(m - 1)).rev() {
                let d = (branch[i] - branch[i + 1]).normalize_or_zero();
                branch[i] = branch[i + 1] + d * branch_lens[bi][i];
            }
            base_sum += branch[0];
        }
        sub_base = base_sum / ((cur.len() + 1) as f64);

        // Forward sweep from unified sub-base out to every effector
        for (bi, branch) in cur.iter_mut().enumerate() {
            let m = branch.len();
            if m < 2 {
                continue;
            }
            branch[0] = sub_base;
            for i in 0..(m - 1) {
                let d = (branch[i + 1] - branch[i]).normalize_or_zero();
                branch[i + 1] = branch[i] + d * branch_lens[bi][i];
            }
        }
    }
    (sub_base, cur)
}
