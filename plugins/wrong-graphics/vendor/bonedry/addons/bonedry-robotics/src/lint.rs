use bonedry_core::{Clip, LintIssue, LintReport, LintRuleAddon, LintSeverity, RigGraph};

/// Verifies physical inertia invariants required by MuJoCo & ROS 2 / Gazebo / PyBullet:
/// positive mass on dynamic links, positive eigenvalues, and triangle inequality `Ix + Iy >= Iz`.
pub struct RoboticsInertiaLint;

impl LintRuleAddon for RoboticsInertiaLint {
    fn id(&self) -> &str {
        "robotics.inertia"
    }

    fn check(&self, rig: &RigGraph, _clip: Option<&Clip>) -> LintReport {
        let mut rep = LintReport::default();
        for link in &rig.links {
            let mp = &link.inertial;
            if !link.is_static && mp.mass <= 1e-9 {
                rep.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "ROBOTICS_ZERO_MASS".into(),
                    message: format!("dynamic link '{}' has non-positive mass {:.6} kg", link.name, mp.mass),
                    time_range: None,
                    links: vec![link.name.clone()],
                    contact_point: None,
                });
            }
            if mp.winding_inverted {
                rep.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "ROBOTICS_INVERTED_WINDING".into(),
                    message: format!("mesh on link '{}' had inverted winding (auto-flipped for inertia)", link.name),
                    time_range: None,
                    links: vec![link.name.clone()],
                    contact_point: None,
                });
            }
            let d = mp.diag_inertia;
            let eps = 1e-9 * (d.x + d.y + d.z).max(1.0);
            if d.x + d.y + eps < d.z || d.y + d.z + eps < d.x || d.z + d.x + eps < d.y {
                let geometry_hint = if mp.watertight {
                    ""
                } else {
                    "; mesh topology may contain open edges, split seams or inconsistent winding"
                };
                rep.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "ROBOTICS_INERTIA_TRIANGLE_INEQ".into(),
                    message: format!(
                        "principal inertia ({:.4e}, {:.4e}, {:.4e}) on '{}' violates triangle inequality{geometry_hint}",
                        d.x, d.y, d.z, link.name
                    ),
                    time_range: None,
                    links: vec![link.name.clone()],
                    contact_point: None,
                });
            }
        }
        rep
    }
}
