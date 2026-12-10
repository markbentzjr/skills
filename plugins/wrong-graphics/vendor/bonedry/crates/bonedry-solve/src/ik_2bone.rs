use bonedry_core::Vec3;

#[derive(Debug, Clone, Copy)]
pub struct TwoBoneResult {
    /// Solved mid-joint (elbow/knee) world position.
    pub mid: Vec3,
    /// Solved end-effector world position (equals target when reachable).
    pub end: Vec3,
    /// Interior angle at root between `(target - root)` and `(mid - root)` in radians.
    pub alpha: f64,
    /// Interior angle at mid joint between `(root - mid)` and `(end - mid)` in radians.
    pub beta: f64,
    pub reachable: bool,
}

/// Closed-form Law-of-Cosines analytic 2-bone IK solver with pole vector.
/// Zero iteration jitter; clamps cleanly near full extension / collapse singularities.
pub fn solve_two_bone_ik(
    root: Vec3,
    l1: f64,
    l2: f64,
    target: Vec3,
    pole: Vec3,
) -> TwoBoneResult {
    let l1 = l1.max(1e-9);
    let l2 = l2.max(1e-9);
    let to_target = target - root;
    let raw_dist = to_target.length();
    let eps = 1e-6 * (l1 + l2);
    let min_d = (l1 - l2).abs() + eps;
    let max_d = l1 + l2 - eps;
    let reachable = raw_dist >= min_d && raw_dist <= max_d;
    let d = raw_dist.clamp(min_d, max_d);

    let dir = if raw_dist > 1e-12 {
        to_target / raw_dist
    } else {
        Vec3::X
    };

    // Plane normal & in-plane bend direction from pole vector.
    let to_pole = pole - root;
    let pole_perp = to_pole - dir * to_pole.dot(dir);
    let bend_dir = if pole_perp.length_sq() > 1e-12 {
        pole_perp.normalize_or_zero()
    } else {
        dir.any_orthogonal()
    };

    // Law of Cosines
    let cos_alpha = ((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d)).clamp(-1.0, 1.0);
    let alpha = cos_alpha.acos();
    let sin_alpha = alpha.sin();

    let cos_beta = ((l1 * l1 + l2 * l2 - d * d) / (2.0 * l1 * l2)).clamp(-1.0, 1.0);
    let beta = cos_beta.acos();

    let mid = root + dir * (l1 * cos_alpha) + bend_dir * (l1 * sin_alpha);
    let end = root + dir * d;

    TwoBoneResult { mid, end, alpha, beta, reachable }
}
