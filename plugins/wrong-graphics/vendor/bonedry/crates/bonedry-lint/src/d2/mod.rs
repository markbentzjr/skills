//! 0-Token-When-Clean 2D Deterministic Lint & Exact 2D Rotational Conservative Advancement (RCA)
//! Swept Collision Detection.

use crate::LintConfig;
use bonedry_bind::deform_skinned_mesh_2d;
use bonedry_core::d2::angle_diff;
use bonedry_core::{
    Clip2D, JointKind2D, LinkId, LintIssue, LintReport, LintRuleAddon, LintSeverity, Rig2D, Rot2,
    SweptCollision, Transform2D, Vec2, Vec3,
};
use bonedry_solve::{link_pair_distance_2d, ColliderSet2D};
use std::f64::consts::PI;

/// Run full deterministic 0-token-when-clean 2D lint suite (plus addon rules).
#[must_use]
pub fn lint_rig_and_clip_2d(
    rig: &Rig2D,
    clip: Option<&Clip2D>,
    cfg: &LintConfig,
    addon_rules: &[Box<dyn LintRuleAddon>],
) -> LintReport {
    let mut report = LintReport::default();

    if let Some(c) = clip {
        if cfg.check_hygiene {
            report.merge(check_hygiene_2d(c));
        }
        if cfg.check_loops || cfg.check_ldlj || cfg.check_joint_limits {
            report.merge(check_smoothness_and_limits_2d(rig, c, cfg));
        }
        if cfg.check_swept_collision {
            report.merge(check_swept_collisions_2d(rig, c, cfg.ccd_tolerance_m));
        }
    }

    if cfg.check_foot_slide || cfg.check_skin_collapse {
        report.merge(check_organic_and_skinning_2d(rig, clip, cfg));
    }

    for rule in addon_rules {
        report.merge(rule.check_2d(rig, clip));
    }

    report
}

fn check_hygiene_2d(clip: &Clip2D) -> LintReport {
    let mut rep = LintReport::default();
    for tr in &clip.link_tracks {
        for (i, (&p, &a)) in tr.positions.iter().zip(tr.angles.iter()).enumerate() {
            if !p.is_finite() || !a.is_finite() {
                rep.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "NAN_INF_2D".into(),
                    message: format!("Link '{}' has non-finite 2D pose at frame {i}", tr.link_name),
                    time_range: clip.times.get(i).map(|&t| (t, t)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
                break;
            }
        }
    }
    rep
}

fn check_smoothness_and_limits_2d(rig: &Rig2D, clip: &Clip2D, cfg: &LintConfig) -> LintReport {
    let mut rep = LintReport::default();
    let n = clip.num_frames();
    if n < 3 {
        return rep;
    }
    let dt = (clip.duration / ((n - 1) as f64)).max(1e-6);

    // 1. Closed-loop XPBD residual
    if cfg.check_loops && clip.max_loop_residual_m > cfg.loop_residual_tol_m {
        rep.push(LintIssue {
            severity: LintSeverity::Error,
            code: "XPBD_LOOP_RESIDUAL_2D".into(),
            message: format!(
                "2D closed-loop residual {:.5} m exceeds tolerance {:.5} m",
                clip.max_loop_residual_m, cfg.loop_residual_tol_m
            ),
            time_range: Some((0.0, clip.duration)),
            links: Vec::new(),
            contact_point: None,
        });
    }

    // 2. Loop closure & seam continuity
    if cfg.check_loops && clip.looped {
        for tr in &clip.link_tracks {
            let p_err = tr.positions[0].distance(tr.positions[n - 1]);
            let a_err = angle_diff(tr.angles[0], tr.angles[n - 1]).abs();
            if p_err > cfg.loop_pos_tol_m || a_err > cfg.loop_rot_tol_rad {
                rep.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "LOOP_CLOSURE_2D".into(),
                    message: format!(
                        "Link '{}' loop seam mismatch: pos={:.4} m, rot={:.2} deg",
                        tr.link_name,
                        p_err,
                        a_err.to_degrees()
                    ),
                    time_range: Some((0.0, clip.duration)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }

            let v0 = (tr.positions[1] - tr.positions[0]) / dt;
            let v1 = (tr.positions[n - 1] - tr.positions[n - 2]) / dt;
            // Curvature-calibrated seam tolerance (check both sides of the seam)
            let acc_scale = if n >= 4 {
                let a0 = (tr.positions[2] - tr.positions[1] * 2.0 + tr.positions[0]).length() / dt;
                let a1 = (tr.positions[n - 1] - tr.positions[n - 2] * 2.0 + tr.positions[n - 3]).length() / dt;
                a0.max(a1)
            } else {
                0.0
            };
            let v_jump = v0.distance(v1);
            if v_jump > cfg.loop_vel_tol_mps + 2.0 * acc_scale {
                rep.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "LOOP_SEAM_VEL_2D".into(),
                    message: format!(
                        "Link '{}' velocity jump {:.3} m/s across loop seam",
                        tr.link_name, v_jump
                    ),
                    time_range: Some((0.0, clip.duration)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }

            let w0 = angle_diff(tr.angles[0], tr.angles[1]) / dt;
            let w1 = angle_diff(tr.angles[n - 2], tr.angles[n - 1]) / dt;
            let w_jump = (w0 - w1).abs();
            let alpha_scale = if n >= 4 {
                let da0 = (angle_diff(tr.angles[1], tr.angles[2]) - angle_diff(tr.angles[0], tr.angles[1])).abs() / dt;
                let da1 = (angle_diff(tr.angles[n - 2], tr.angles[n - 1]) - angle_diff(tr.angles[n - 3], tr.angles[n - 2])).abs() / dt;
                da0.max(da1)
            } else {
                0.0
            };
            if !clip.is_stylized_stepped && w_jump > cfg.loop_rot_vel_tol_radps + 2.0 * alpha_scale {
                rep.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "LOOP_SEAM_ROT_2D".into(),
                    message: format!(
                        "Link '{}' angular velocity jump {:.2} rad/s across loop seam",
                        tr.link_name, w_jump
                    ),
                    time_range: Some((0.0, clip.duration)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }
        }
    }

    // 3. Peak jerk / LDLJ check (skip on forward-dynamics physics impacts or intentional stepped/hitstop holds)
    if cfg.check_ldlj && !clip.is_physics_sim && !clip.is_stylized_stepped && n >= 5 {
        let mut worst_ldlj: Option<f64> = None;
        for tr in &clip.link_tracks {
            let mut peak_v = 0.0f64;
            let mut sum_j2 = 0.0f64;
            let mut peak_j = 0.0f64;
            for i in 1..(n - 2) {
                let v = tr.positions[i].distance(tr.positions[i - 1]) / dt;
                peak_v = peak_v.max(v);
                let j_vec = (tr.positions[i + 2]
                    - tr.positions[i + 1] * 3.0
                    + tr.positions[i] * 3.0
                    - tr.positions[i - 1])
                    / (dt * dt * dt);
                let jm = j_vec.length();
                peak_j = peak_j.max(jm);
                sum_j2 += jm * jm * dt;
            }
            if peak_v > 0.05 && sum_j2 > 1e-12 {
                let d3 = clip.duration.powi(3);
                let ldlj = -((d3 / (peak_v * peak_v)) * sum_j2).ln();
                worst_ldlj = Some(worst_ldlj.map_or(ldlj, |cur| cur.min(ldlj)));
                if ldlj < cfg.ldlj_min_threshold && peak_j > cfg.max_peak_jerk_mps3 {
                    rep.push(LintIssue {
                        severity: LintSeverity::Warning,
                        code: "LDLJ_JERK_SPIKE_2D".into(),
                        message: format!(
                            "Link '{}' high jerk spike (LDLJ={:.2}, peak={:.1} m/s^3)",
                            tr.link_name, ldlj, peak_j
                        ),
                        time_range: Some((0.0, clip.duration)),
                        links: vec![tr.link_name.clone()],
                        contact_point: None,
                    });
                }
            }
        }
        rep.max_ldlj = worst_ldlj;
    }

    // 4. Joint limits
    if cfg.check_joint_limits {
        for jt in &clip.joint_tracks {
            let Some(j) = rig.joints.get(jt.joint_id.0) else { continue };
            let range_opt = match j.kind {
                JointKind2D::Revolute { range }
                | JointKind2D::Prismatic { range, .. }
                | JointKind2D::Wheel { range, .. } => range,
                _ => None,
            };
            if let Some((lo, hi)) = range_opt {
                // Allow modest compliant impact flex in forward-dynamics physics sims while staying strict on kinematic clips
                let tol = if clip.is_physics_sim { 0.35 } else { 0.03 };
                let mut worst = 0.0f64;
                for &v in &jt.values {
                    if v < lo - tol {
                        worst = worst.max(lo - v);
                    } else if v > hi + tol {
                        worst = worst.max(v - hi);
                    }
                }
                if worst > 0.0 {
                    rep.push(LintIssue {
                        severity: LintSeverity::Warning,
                        code: "JOINT_LIMIT_2D".into(),
                        message: format!(
                            "Joint '{}' exceeded range [{:.3}, {:.3}] by {:.4}",
                            j.name, lo, hi, worst
                        ),
                        time_range: Some((0.0, clip.duration)),
                        links: vec![
                            rig.links[j.parent.0].name.clone(),
                            rig.links[j.child.0].name.clone(),
                        ],
                        contact_point: None,
                    });
                }
            }
        }
    }

    rep
}

/// Check 2D foot slide during ground stance & 2D skinned mesh triangle inversion (`SKIN_FOLD_2D`).
fn check_organic_and_skinning_2d(
    rig: &Rig2D,
    clip: Option<&Clip2D>,
    cfg: &LintConfig,
) -> LintReport {
    let mut rep = LintReport::default();
    let Some(c) = clip else { return rep };
    let n = c.num_frames();
    if n < 2 {
        return rep;
    }
    let dt = (c.duration / ((n - 1) as f64)).max(1e-6);

    // 1. Travel-cancelled 2D foot slide (locomotion clips only; skip on free-fall physics simulations)
    if cfg.check_foot_slide && !c.is_physics_sim {
        let travel_vx = c.declared_speed_mps.unwrap_or(0.0);
        let foot_links: Vec<LinkId> = rig
            .links
            .iter()
            .filter(|l| {
                l.tags.iter().any(|t| t.starts_with("foot"))
                    || l.name.to_ascii_lowercase().contains("foot")
            })
            .map(|l| l.id)
            .collect();

        for fid in foot_links {
            let Some(tr) = c.link_tracks.iter().find(|t| t.link_id == fid) else {
                continue;
            };
            let min_y = tr
                .positions
                .iter()
                .map(|p| p.y)
                .fold(f64::INFINITY, f64::min);
            let stance_y = min_y + 0.015;
            let mut max_slip = 0.0f64;
            for i in 1..n {
                if tr.positions[i - 1].y <= stance_y && tr.positions[i].y <= stance_y {
                    let vx = (tr.positions[i].x - tr.positions[i - 1].x) / dt;
                    // On an in-place treadmill walk, foot moves at -travel_vx in rig frame
                    let slip = (vx + travel_vx).abs();
                    max_slip = max_slip.max(slip);
                }
            }
            if max_slip > cfg.max_foot_slide_mps {
                rep.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "FOOT_SLIDE_2D".into(),
                    message: format!(
                        "Foot '{}' slides at {:.3} m/s during ground stance (limit {:.3} m/s)",
                        tr.link_name, max_slip, cfg.max_foot_slide_mps
                    ),
                    time_range: Some((0.0, c.duration)),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }
        }
    }

    // 2. 2D Skinned mesh foldover detection (negative signed area triangle)
    if cfg.check_skin_collapse && !rig.skinned_meshes.is_empty() {
        let sample_frames = [0, n / 4, n / 2, (3 * n) / 4, n - 1];
        for sm in &rig.skinned_meshes {
            let mut folded_count = 0usize;
            let mut first_time = 0.0;
            for &fi in &sample_frames {
                let t = c.times[fi.min(n - 1)];
                let poses = c.sample_all_links(rig, t);
                let verts = deform_skinned_mesh_2d(sm, &poses);
                for &[i0, i1, i2] in &sm.mesh.indices {
                    let a = verts[i0 as usize];
                    let b = verts[i1 as usize];
                    let d = verts[i2 as usize];
                    let signed2 = (b - a).cross(d - a);
                    if signed2 < -1e-7 {
                        if folded_count == 0 {
                            first_time = t;
                        }
                        folded_count += 1;
                    }
                }
            }
            if folded_count > 0 {
                rep.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "SKIN_FOLD_2D".into(),
                    message: format!(
                        "Skinned 2D mesh '{}' has {folded_count} inverted/folded triangle samples (det < 0)",
                        sm.name
                    ),
                    time_range: Some((first_time, c.duration)),
                    links: vec![sm.name.clone()],
                    contact_point: None,
                });
            }
        }
    }

    rep
}

/// Exact 2D Rotational Conservative Advancement (RCA) swept collision detection across every
/// frame interval `[t_k, t_{k+1}]`. Catches fast-moving or rapidly rotating thin parts that
/// tunnel completely through obstacles between discrete keyframes.
#[must_use]
pub fn check_swept_collisions_2d(rig: &Rig2D, clip: &Clip2D, tol_m: f64) -> LintReport {
    let mut rep = LintReport::default();
    let n = clip.num_frames();
    if n < 2 || rig.links.len() < 2 {
        return rep;
    }

    let cs = ColliderSet2D::from_rig(rig);
    let tol = tol_m.max(1e-5);

    let pose_at_frame = |lid: LinkId, fi: usize| -> (Vec2, f64, Vec2) {
        if let Some(tr) = clip.link_tracks.iter().find(|t| t.link_id == lid) {
            (tr.positions[fi], tr.angles[fi], tr.scales[fi])
        } else {
            let r = rig.links[lid.0].rest_world;
            (r.pos, r.rot.angle(), r.scale)
        }
    };

    for &(ia, ib) in &cs.candidate_pairs {
        let la = LinkId(ia);
        let lb = LinkId(ib);
        let ra = rig.links[ia].inertial.max_radius_from_com.max(cs.links[ia].radius);
        let rb = rig.links[ib].inertial.max_radius_from_com.max(cs.links[ib].radius);
        let mut reported_pair = false;

        for fi in 0..(n - 1) {
            if reported_pair {
                break;
            }
            let (pa0, aa0, sa0) = pose_at_frame(la, fi);
            let (pa1, aa1, sa1) = pose_at_frame(la, fi + 1);
            let (pb0, ab0, sb0) = pose_at_frame(lb, fi);
            let (pb1, ab1, sb1) = pose_at_frame(lb, fi + 1);

            let dpa = pa1 - pa0;
            let dpb = pb1 - pb0;
            let daa = (aa1 - aa0).abs();
            let dab = (ab1 - ab0).abs();
            // Upper bound on relative point motion over s in [0, 1]
            let v_bound = (dpa - dpb).length() + daa * ra + dab * rb;

            // Fast bounding-sphere swept cull
            let ca_mid = pa0.lerp(pa1, 0.5);
            let cb_mid = pb0.lerp(pb1, 0.5);
            let swept_r = ra + rb + 0.5 * v_bound + tol;
            if ca_mid.distance_sq(cb_mid) > swept_r * swept_r {
                continue;
            }

            // Conservative Advancement along s in [0, 1]
            let mut s = 0.0f64;
            for _ in 0..40 {
                let tfa = Transform2D {
                    pos: pa0.lerp(pa1, s),
                    rot: Rot2::from_angle(aa0 + (aa1 - aa0) * s),
                    scale: sa0.lerp(sa1, s),
                    shear: Vec2::ZERO,
                };
                let tfb = Transform2D {
                    pos: pb0.lerp(pb1, s),
                    rot: Rot2::from_angle(ab0 + (ab1 - ab0) * s),
                    scale: sb0.lerp(sb1, s),
                    shear: Vec2::ZERO,
                };
                let dist_res = link_pair_distance_2d(&cs, la, &tfa, lb, &tfb);
                if dist_res.distance <= tol {
                    let toi = clip.times[fi] + (clip.times[fi + 1] - clip.times[fi]) * s;
                    let cp = (dist_res.point_a + dist_res.point_b) * 0.5;
                    rep.collisions.push(SweptCollision {
                        link_a: la,
                        link_b: lb,
                        link_a_name: rig.links[ia].name.clone(),
                        link_b_name: rig.links[ib].name.clone(),
                        toi,
                        interval_index: fi,
                        contact_point: Vec3::new(cp.x, cp.y, 0.0),
                        normal: Vec3::new(dist_res.normal.x, dist_res.normal.y, 0.0),
                        min_distance: dist_res.distance,
                    });
                    rep.push(LintIssue {
                        severity: LintSeverity::Error,
                        code: "SWEPT_COLLISION_2D".into(),
                        message: format!(
                            "2D swept collision between '{}' and '{}' at t={:.3}s (dist={:.5} m)",
                            rig.links[ia].name, rig.links[ib].name, toi, dist_res.distance
                        ),
                        time_range: Some((clip.times[fi], clip.times[fi + 1])),
                        links: vec![rig.links[ia].name.clone(), rig.links[ib].name.clone()],
                        contact_point: Some(Vec3::new(cp.x, cp.y, 0.0)),
                    });
                    reported_pair = true;
                    break;
                }
                if v_bound <= 1e-12 {
                    break;
                }
                let ds = (dist_res.distance / v_bound).max(1e-3);
                s += ds;
                if s > 1.0 {
                    // Check exact endpoint s = 1.0 once before exiting
                    let tfa1 = Transform2D {
                        pos: pa1,
                        rot: Rot2::from_angle(aa1),
                        scale: sa1,
                        shear: Vec2::ZERO,
                    };
                    let tfb1 = Transform2D {
                        pos: pb1,
                        rot: Rot2::from_angle(ab1),
                        scale: sb1,
                        shear: Vec2::ZERO,
                    };
                    let end_res = link_pair_distance_2d(&cs, la, &tfa1, lb, &tfb1);
                    if end_res.distance <= tol {
                        let toi = clip.times[fi + 1];
                        let cp = (end_res.point_a + end_res.point_b) * 0.5;
                        rep.collisions.push(SweptCollision {
                            link_a: la,
                            link_b: lb,
                            link_a_name: rig.links[ia].name.clone(),
                            link_b_name: rig.links[ib].name.clone(),
                            toi,
                            interval_index: fi,
                            contact_point: Vec3::new(cp.x, cp.y, 0.0),
                            normal: Vec3::new(end_res.normal.x, end_res.normal.y, 0.0),
                            min_distance: end_res.distance,
                        });
                        rep.push(LintIssue {
                            severity: LintSeverity::Error,
                            code: "SWEPT_COLLISION_2D".into(),
                            message: format!(
                                "2D collision between '{}' and '{}' at t={:.3}s (dist={:.5} m)",
                                rig.links[ia].name, rig.links[ib].name, toi, end_res.distance
                            ),
                            time_range: Some((clip.times[fi], clip.times[fi + 1])),
                            links: vec![rig.links[ia].name.clone(), rig.links[ib].name.clone()],
                            contact_point: Some(Vec3::new(cp.x, cp.y, 0.0)),
                        });
                        reported_pair = true;
                    }
                    break;
                }
            }
        }
    }

    let _ = PI;
    rep
}
