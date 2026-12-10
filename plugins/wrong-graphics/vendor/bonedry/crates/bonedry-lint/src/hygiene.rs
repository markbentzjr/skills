use bonedry_core::{Clip, LintIssue, LintReport, LintSeverity};

/// `animsmith`-grade deterministic track hygiene checks:
/// `NAN_OR_INF`, `NON_MONOTONIC_TIME`, `UNNORMALIZED_QUAT`, `QUAT_HEMISPHERE_FLIP`, `NON_UNIFORM_SCALE`.
pub fn check_track_hygiene(clip: &Clip) -> LintReport {
    let mut report = LintReport::default();

    // 1. Time monotonic & finite check
    for (i, &t) in clip.times.iter().enumerate() {
        if !t.is_finite() {
            report.push(LintIssue {
                severity: LintSeverity::Error,
                code: "NAN_OR_INF".into(),
                message: format!("non-finite timestamp at frame {i}"),
                time_range: None,
                links: Vec::new(),
                contact_point: None,
            });
        }
        if i > 0 && t <= clip.times[i - 1] {
            report.push(LintIssue {
                severity: LintSeverity::Error,
                code: "NON_MONOTONIC_TIME".into(),
                message: format!(
                    "timestamp at frame {i} ({t:.6}) <= previous ({:.6})",
                    clip.times[i - 1]
                ),
                time_range: Some((clip.times[i - 1], t)),
                links: Vec::new(),
                contact_point: None,
            });
        }
    }

    // 2. Per-link transform hygiene
    for tr in &clip.link_tracks {
        for (i, &p) in tr.positions.iter().enumerate() {
            if !p.is_finite() {
                report.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "NAN_OR_INF".into(),
                    message: format!("non-finite position on link '{}' at frame {i}", tr.link_name),
                    time_range: clip.times.get(i).map(|&t| (t, t)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
                break;
            }
        }

        let mut flip_reported = false;
        let mut unnorm_reported = false;
        for (i, &q) in tr.rotations.iter().enumerate() {
            if !q.is_finite() {
                report.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "NAN_OR_INF".into(),
                    message: format!("non-finite quaternion on link '{}' at frame {i}", tr.link_name),
                    time_range: clip.times.get(i).map(|&t| (t, t)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
                break;
            }
            if !unnorm_reported && (q.norm() - 1.0).abs() > 1e-3 {
                unnorm_reported = true;
                report.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "UNNORMALIZED_QUAT".into(),
                    message: format!(
                        "unnormalized quaternion (norm={:.5}) on '{}' at frame {i}",
                        q.norm(),
                        tr.link_name
                    ),
                    time_range: clip.times.get(i).map(|&t| (t, t)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }
            if !flip_reported && i > 0 && tr.rotations[i - 1].dot(q) < 0.0 {
                flip_reported = true;
                let t0 = clip.times.get(i - 1).copied().unwrap_or(0.0);
                let t1 = clip.times.get(i).copied().unwrap_or(t0);
                report.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "QUAT_HEMISPHERE_FLIP".into(),
                    message: format!(
                        "quaternion sign flip (dot={:.4}) on '{}' between frames {}..{}",
                        tr.rotations[i - 1].dot(q),
                        tr.link_name,
                        i - 1,
                        i
                    ),
                    time_range: Some((t0, t1)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }
        }

        for (i, &s) in tr.scales.iter().enumerate() {
            if !s.is_finite() {
                report.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "NAN_OR_INF".into(),
                    message: format!("non-finite scale on '{}' at frame {i}", tr.link_name),
                    time_range: clip.times.get(i).map(|&t| (t, t)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
                break;
            }
            let is_vol_squash = clip.is_stylized_stepped && (s.x * s.y * s.z - 1.0).abs() < 1e-2;
            if !is_vol_squash && ((s.x - s.y).abs() > 1e-4 || (s.y - s.z).abs() > 1e-4) {
                report.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "NON_UNIFORM_SCALE".into(),
                    message: format!(
                        "non-uniform scale ({:.3}, {:.3}, {:.3}) on '{}' at frame {i}",
                        s.x, s.y, s.z, tr.link_name
                    ),
                    time_range: clip.times.get(i).map(|&t| (t, t)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
                break;
            }
        }
    }

    report
}

/// Deterministic surgical repair enforcing `q[k-1] . q[k] >= 0` across all rotation tracks.
pub fn repair_quat_hemisphere(clip: &mut Clip) -> usize {
    let mut fixed = 0;
    for tr in &mut clip.link_tracks {
        for i in 0..tr.rotations.len() {
            tr.rotations[i] = tr.rotations[i].normalize();
            if i > 0 && tr.rotations[i - 1].dot(tr.rotations[i]) < 0.0 {
                tr.rotations[i] = tr.rotations[i].neg_sign();
                fixed += 1;
            }
        }
    }
    fixed
}
