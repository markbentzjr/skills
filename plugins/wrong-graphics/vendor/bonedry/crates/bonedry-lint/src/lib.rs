pub mod bvh;
pub mod d2;
pub mod hygiene;
pub mod organic;
pub mod smoothness;
pub mod swept_ccd;

use bonedry_core::{Clip, LintReport, LintRuleAddon, RigGraph};

#[derive(Debug, Clone)]
pub struct LintConfig {
    pub check_hygiene: bool,
    pub check_loops: bool,
    pub check_ldlj: bool,
    pub check_joint_limits: bool,
    pub check_swept_collision: bool,
    pub check_foot_slide: bool,
    pub check_skin_collapse: bool,
    pub loop_pos_tol_m: f64,
    pub loop_rot_tol_rad: f64,
    pub loop_vel_tol_mps: f64,
    pub loop_rot_vel_tol_radps: f64,
    pub loop_residual_tol_m: f64,
    /// Alert when LDLJ drops below this negative threshold (more negative = jerkier).
    pub ldlj_min_threshold: f64,
    /// Peak jerk threshold (m/s^3) for catching sharp single-frame spikes.
    pub max_peak_jerk_mps3: f64,
    pub ccd_tolerance_m: f64,
    pub max_foot_slide_mps: f64,
}

impl Default for LintConfig {
    fn default() -> Self {
        Self {
            check_hygiene: true,
            check_loops: true,
            check_ldlj: true,
            check_joint_limits: true,
            check_swept_collision: true,
            check_foot_slide: true,
            check_skin_collapse: true,
            loop_pos_tol_m: 0.01,
            loop_rot_tol_rad: 1.0f64.to_radians(),
            loop_vel_tol_mps: 0.1,
            loop_rot_vel_tol_radps: 10.0f64.to_radians(),
            loop_residual_tol_m: 5e-4,
            ldlj_min_threshold: -14.0,
            max_peak_jerk_mps3: 250.0,
            ccd_tolerance_m: 1e-4,
            max_foot_slide_mps: 0.20,
        }
    }
}

/// Run full deterministic 0-token-when-clean lint suite (plus any registered addon lint rules).
pub fn lint_rig_and_clip(
    rig: &RigGraph,
    clip: Option<&Clip>,
    cfg: &LintConfig,
    addon_rules: &[Box<dyn LintRuleAddon>],
) -> LintReport {
    let mut report = LintReport::default();

    if let Some(c) = clip {
        if cfg.check_hygiene {
            report.merge(hygiene::check_track_hygiene(c));
        }
        if cfg.check_loops || cfg.check_ldlj || cfg.check_joint_limits {
            report.merge(smoothness::check_smoothness_and_limits(rig, c, cfg));
        }
        if cfg.check_swept_collision {
            report.merge(swept_ccd::check_swept_collisions(rig, c, cfg.ccd_tolerance_m));
        }
    }

    if cfg.check_foot_slide || cfg.check_skin_collapse {
        report.merge(organic::check_organic_and_skinning(rig, clip, cfg));
    }

    for rule in addon_rules {
        report.merge(rule.check(rig, clip));
    }

    report
}

pub use bvh::{mesh_min_distance, MeshBvh, MeshDistanceResult};
pub use d2::{check_swept_collisions_2d, lint_rig_and_clip_2d};
pub use hygiene::repair_quat_hemisphere;
pub use organic::check_organic_and_skinning;
pub use smoothness::compute_savitzky_golay_ldlj;
pub use swept_ccd::check_swept_collisions;
