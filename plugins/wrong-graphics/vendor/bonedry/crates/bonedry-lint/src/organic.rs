use crate::LintConfig;
use bonedry_bind::deform_skinned_mesh;
use bonedry_core::{Clip, LintIssue, LintReport, LintSeverity, RigGraph};

/// Organic character & skinning lint (`animsmith` + `ReConForM`):
/// - Travel-cancelled `FOOT_SLIDE` and `FLOOR_PENETRATION`
/// - `SKIN_WEIGHT_SUM` normalization check
/// - `SKIN_COLLAPSE` candy-wrapper triangle pinch detector across deformed poses
pub fn check_organic_and_skinning(rig: &RigGraph, clip: Option<&Clip>, cfg: &LintConfig) -> LintReport {
    let mut report = LintReport::default();

    // 1. Skin weight normalization check (static bind check)
    for sm in &rig.skinned_meshes {
        let mut bad_sum_count = 0usize;
        let mut worst_err = 0.0f32;
        for w in &sm.weights {
            let sum = w[0] + w[1] + w[2] + w[3];
            let err = (sum - 1.0).abs();
            if err > 1e-4 || w.iter().any(|&v| v < -1e-6 || !v.is_finite()) {
                bad_sum_count += 1;
                worst_err = worst_err.max(err);
            }
        }
        if bad_sum_count > 0 {
            report.push(LintIssue {
                severity: LintSeverity::Error,
                code: "SKIN_WEIGHT_SUM".into(),
                message: format!(
                    "skinned mesh '{}' has {} vertices with weight sum drift (max err {:.5})",
                    sm.name, bad_sum_count, worst_err
                ),
                time_range: None,
                links: vec![sm.name.clone()],
                contact_point: None,
            });
        }
    }

    let Some(c) = clip else {
        return report;
    };
    let n = c.num_frames();
    if n < 2 {
        return report;
    }

    // 2. Travel-cancelled Foot-Slide & Floor Penetration check
    if cfg.check_foot_slide {
        let foot_links: Vec<_> = rig
            .links
            .iter()
            .filter(|l| l.tags.iter().any(|t| t.starts_with("foot")))
            .collect();

        if !foot_links.is_empty() {
            // Character height H & rest foot ground height
            let mut min_z = f64::INFINITY;
            let mut max_z = f64::NEG_INFINITY;
            for l in &rig.links {
                let (h, t) = rig.bone_segment_world(l.id);
                min_z = min_z.min(h.z).min(t.z);
                max_z = max_z.max(h.z).max(t.z);
            }
            let char_h = (max_z - min_z).max(0.5);
            let ground_foot_z = foot_links
                .iter()
                .map(|l| l.rest_world.pos.z)
                .fold(f64::INFINITY, f64::min);
            let stance_z_max = ground_foot_z + (0.03f64).max(0.01 * char_h);
            let declared_vx = c.declared_speed_mps.unwrap_or(0.0);

            for fl in foot_links {
                let Some(tr) = c.link_tracks.iter().find(|tr| tr.link_id == fl.id) else {
                    continue;
                };
                if tr.positions.len() < n {
                    continue;
                }

                let mut max_slide = 0.0f64;
                let mut worst_slide_t = 0.0f64;
                let mut worst_pen = 0.0f64;
                let mut worst_pen_t = 0.0f64;

                for i in 1..n {
                    let dt = (c.times[i] - c.times[i - 1]).max(1e-6);
                    let p0 = tr.positions[i - 1];
                    let p1 = tr.positions[i];
                    let z_mid = 0.5 * (p0.z + p1.z);
                    let vz = (p1.z - p0.z).abs() / dt;

                    // Floor penetration check
                    let pen = ground_foot_z - p1.z;
                    if pen > worst_pen {
                        worst_pen = pen;
                        worst_pen_t = c.times[i];
                    }

                    // Stance detection: both endpoints grounded & vertical speed small
                    if p0.z <= stance_z_max && p1.z <= stance_z_max && z_mid <= stance_z_max && vz <= 0.15 {
                        let vx = (p1.x - p0.x) / dt;
                        let vy = (p1.y - p0.y) / dt;
                        // Cancel declared forward travel speed for in-place walk cycles
                        let residual = ((vx + declared_vx).powi(2) + vy.powi(2)).sqrt();
                        if residual > max_slide {
                            max_slide = residual;
                            worst_slide_t = c.times[i];
                        }
                    }
                }

                if max_slide > cfg.max_foot_slide_mps {
                    report.push(LintIssue {
                        severity: LintSeverity::Warning,
                        code: "FOOT_SLIDE".into(),
                        message: format!(
                            "foot '{}' slides at {:.3} m/s during stance (max {:.3} m/s) at t={:.3}s",
                            fl.name, max_slide, cfg.max_foot_slide_mps, worst_slide_t
                        ),
                        time_range: Some((worst_slide_t, worst_slide_t)),
                        links: vec![fl.name.clone()],
                        contact_point: None,
                    });
                }

                if worst_pen > 0.015 {
                    report.push(LintIssue {
                        severity: LintSeverity::Error,
                        code: "FLOOR_PENETRATION".into(),
                        message: format!(
                            "foot '{}' penetrates ground by {:.4} m at t={:.3}s",
                            fl.name, worst_pen, worst_pen_t
                        ),
                        time_range: Some((worst_pen_t, worst_pen_t)),
                        links: vec![fl.name.clone()],
                        contact_point: None,
                    });
                }
            }
        }
    }

    // 3. Skinning collapse ("candy-wrapper" pinch) check across sampled clip poses
    if cfg.check_skin_collapse && !rig.skinned_meshes.is_empty() {
        let sample_count = n.min(8).max(2);
        for sm in &rig.skinned_meshes {
            let rest_areas: Vec<f64> = sm
                .mesh
                .indices
                .iter()
                .map(|&[a, b, c]| {
                    let pa = sm.mesh.positions[a as usize];
                    let pb = sm.mesh.positions[b as usize];
                    let pc = sm.mesh.positions[c as usize];
                    0.5 * (pb - pa).cross(pc - pa).length()
                })
                .collect();

            let mut worst_collapsed_frac = 0.0f64;
            let mut worst_min_ratio = 1.0f64;
            let mut worst_t = 0.0f64;

            for si in 0..sample_count {
                let t = c.duration * (si as f64) / ((sample_count - 1) as f64);
                let poses = c.sample_all_links(rig, t);
                let deformed = deform_skinned_mesh(sm, &poses);

                let mut valid_tris = 0usize;
                let mut collapsed = 0usize;
                let mut min_ratio = 1.0f64;
                for (ti, &[a, b, c_idx]) in sm.mesh.indices.iter().enumerate() {
                    let ra = rest_areas[ti];
                    if ra < 1e-10 {
                        continue;
                    }
                    valid_tris += 1;
                    let da = 0.5
                        * (deformed[b as usize] - deformed[a as usize])
                            .cross(deformed[c_idx as usize] - deformed[a as usize])
                            .length();
                    let ratio = da / ra;
                    if ratio < min_ratio {
                        min_ratio = ratio;
                    }
                    if ratio < 0.20 {
                        collapsed += 1;
                    }
                }
                if valid_tris > 0 {
                    let frac = (collapsed as f64) / (valid_tris as f64);
                    if frac > worst_collapsed_frac {
                        worst_collapsed_frac = frac;
                        worst_min_ratio = min_ratio;
                        worst_t = t;
                    }
                }
            }

            if worst_collapsed_frac > 0.015 {
                report.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "SKIN_COLLAPSE".into(),
                    message: format!(
                        "skinned mesh '{}' has {:.1}% collapsed triangles (min area ratio {:.3}) at t={:.3}s — enable CoR or bake twist bones",
                        sm.name,
                        worst_collapsed_frac * 100.0,
                        worst_min_ratio,
                        worst_t
                    ),
                    time_range: Some((worst_t, worst_t)),
                    links: vec![sm.name.clone()],
                    contact_point: None,
                });
            }
        }
    }

    report
}
