//! Analytic 2D 2-Bone IK with bend direction (`+1` CCW / `-1` CW),
//! Spine-style Soft IK (anti-pop damping near full reach), and Stretchy IK.

use bonedry_core::Vec2;

/// Configuration for [`solve_two_bone_ik_2d`].
#[derive(Debug, Clone, Copy)]
pub struct TwoBone2DConfig {
    /// `+1` bends the mid-joint counter-clockwise from root->target; `-1` bends clockwise.
    pub bend_dir: i8,
    /// Soft IK transition distance in meters (`0.0` = exact rigid analytic).
    pub softness: f64,
    /// Allow bone stretching when target exceeds `l1 + l2`.
    pub stretch: bool,
    /// Maximum uniform stretch multiplier when `stretch == true` (e.g., `1.35`).
    pub max_stretch: f64,
}

impl Default for TwoBone2DConfig {
    fn default() -> Self {
        Self {
            bend_dir: 1,
            softness: 0.0,
            stretch: false,
            max_stretch: 1.35,
        }
    }
}

/// Exact analytic 2D 2-bone IK solution.
#[derive(Debug, Clone, Copy)]
pub struct TwoBone2DResult {
    /// Solved world position of the mid-joint (elbow/knee).
    pub mid: Vec2,
    /// Solved world position of the end-effector (wrist/ankle).
    pub end: Vec2,
    /// World orientation angle (radians) of upper bone (`root -> mid`).
    pub angle1: f64,
    /// World orientation angle (radians) of lower bone (`mid -> end`).
    pub angle2: f64,
    /// Stretch multiplier applied to bone lengths (`1.0` when unstretched).
    pub stretch_scale: f64,
    pub reachable: bool,
}

/// Closed-form Law-of-Cosines 2D 2-bone IK solver with Soft IK & Stretchy IK.
#[must_use]
pub fn solve_two_bone_ik_2d(
    root: Vec2,
    l1: f64,
    l2: f64,
    target: Vec2,
    cfg: &TwoBone2DConfig,
) -> TwoBone2DResult {
    let base_l1 = l1.max(1e-9);
    let base_l2 = l2.max(1e-9);
    let max_reach = base_l1 + base_l2;
    let to_target = target - root;
    let raw_dist = to_target.length();
    let dir = if raw_dist > 1e-12 {
        to_target / raw_dist
    } else {
        Vec2::X
    };
    let sign = if cfg.bend_dir < 0 { -1.0 } else { 1.0 };
    let bend_perp = dir.perp() * sign;

    // 1. Optional Stretchy IK when target exceeds full reach
    let mut stretch_scale = 1.0;
    if cfg.stretch && raw_dist > max_reach {
        stretch_scale = (raw_dist / max_reach).clamp(1.0, cfg.max_stretch.max(1.0));
    }
    let eff_l1 = base_l1 * stretch_scale;
    let eff_l2 = base_l2 * stretch_scale;
    let eff_max = eff_l1 + eff_l2;

    // 2. Spine-style Soft IK: smoothly compress effective distance as `raw_dist -> eff_max`
    let soft = cfg.softness.clamp(0.0, 0.5 * eff_max);
    let mut d_target = raw_dist;
    if soft > 1e-9 && !cfg.stretch {
        let da = eff_max - soft;
        if d_target > da {
            let excess = (d_target - da) / soft;
            d_target = da + soft * (1.0 - (-excess).exp());
        }
    }

    let eps = 1e-6 * eff_max;
    let min_d = (eff_l1 - eff_l2).abs() + eps;
    let max_d = eff_max - eps;
    let reachable = raw_dist >= min_d && raw_dist <= eff_max + 1e-9;
    let d = d_target.clamp(min_d, max_d);

    // 3. Exact Law of Cosines
    let cos_alpha = ((eff_l1 * eff_l1 + d * d - eff_l2 * eff_l2) / (2.0 * eff_l1 * d)).clamp(-1.0, 1.0);
    let alpha = cos_alpha.acos();
    let sin_alpha = alpha.sin();

    let mid = root + dir * (eff_l1 * cos_alpha) + bend_perp * (eff_l1 * sin_alpha);
    let end = root + dir * d;
    let angle1 = (mid - root).angle();
    let angle2 = (end - mid).angle();

    TwoBone2DResult {
        mid,
        end,
        angle1,
        angle2,
        stretch_scale,
        reachable,
    }
}
