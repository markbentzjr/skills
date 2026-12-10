//! Guide-driven 3D XPBD Groom Curve Solver (`simulate_groom_3d`).
//!
//! Simulates sparse physical XPBD guide strands (`GroomCurves3D::guide_rest_cvs`) with
//! inextensible segment stretch constraints, bending stiffness, aerodynamic wind gusts,
//! body capsule collisions, and periodic loop warm-up, then interpolates dense clumped
//! render strands (`num_strands`) for `UsdGeomBasisCurves` export and zero-GPU rendering.

use crate::cloth3d::ClothSim3DConfig;
use bonedry_core::{Clip, GroomCurves3D, GroomTrack3D, RigGraph, Vec3};

fn solve_groom_one(
    rig: &RigGraph,
    clip: &Clip,
    groom: &GroomCurves3D,
    cfg: &ClothSim3DConfig,
) -> GroomTrack3D {
    let nf = clip.num_frames();
    let n_guides = groom.guide_rest_cvs.len();
    let cvs = groom.cvs_per_strand;
    if nf == 0 || n_guides == 0 || cvs < 2 {
        return GroomTrack3D {
            groom_name: groom.name.clone(),
            num_strands: groom.num_strands,
            cvs_per_strand: cvs,
            frames: Vec::new(),
        };
    }

    let dt_frame = if nf > 1 {
        (clip.duration / ((nf - 1) as f64)).max(1e-4)
    } else {
        1.0 / 30.0
    };
    let substeps = cfg.substeps.clamp(2, 16);
    let h = dt_frame / (substeps as f64);
    let iters = cfg.iterations.clamp(2, 12);

    // Precompute rest segment lengths & local rest directions for each guide strand
    let mut seg_lens: Vec<Vec<f64>> = Vec::with_capacity(n_guides);
    let mut bend_lens: Vec<Vec<f64>> = Vec::with_capacity(n_guides);
    for strand in &groom.guide_rest_cvs {
        let sl: Vec<f64> = (0..(cvs - 1))
            .map(|k| (strand[k + 1] - strand[k]).length().max(1e-4))
            .collect();
        let bl: Vec<f64> = (0..cvs.saturating_sub(2))
            .map(|k| (strand[k + 2] - strand[k]).length().max(1e-4))
            .collect();
        seg_lens.push(sl);
        bend_lens.push(bl);
    }

    // Current positions & velocities of simulated guides: [guide][cv]
    let mut pos: Vec<Vec<Vec3>> = groom.guide_rest_cvs.clone();
    let mut prev_pos: Vec<Vec<Vec3>> = pos.clone();
    let mut vel: Vec<Vec<Vec3>> = vec![vec![Vec3::ZERO; cvs]; n_guides];

    // Precompute body collision spheres (head + chest capsules approximated as spheres)
    let attach_id = groom.attach_link;
    let body_links: Vec<(usize, f64)> = rig
        .links
        .iter()
        .enumerate()
        .filter(|(_, l)| {
            l.name.contains("head") || l.name.contains("chest") || l.name.contains("spine")
        })
        .map(|(i, l)| {
            let r = if l.name.contains("head") { 0.115 } else { 0.145 };
            (i, r)
        })
        .collect();

    let warm_frames = if clip.looped { (nf / 2).max(6) } else { 0 };
    let total_frames = warm_frames + nf;
    let mut guide_frames: Vec<Vec<Vec<Vec3>>> = Vec::with_capacity(nf);

    let damp_factor = (-groom.material.damping * h).exp();
    let bend_alpha = groom.material.bend_compliance / (h * h);

    for step_fi in 0..total_frames {
        let fi = if clip.looped {
            step_fi % (nf - 1).max(1)
        } else {
            step_fi.min(nf - 1)
        };
        let t = clip.times[fi];
        let poses = clip.sample_all_links(rig, t);
        let attach_tf = poses[attach_id.0];

        // Gusty wind + slipstream
        let gust = 1.0 + cfg.gust_amp * (t * std::f64::consts::TAU * cfg.gust_hz).sin();
        let wind = cfg.wind * gust;

        for _sub in 0..substeps {
            for g in 0..n_guides {
                let root_w = attach_tf.transform_point(groom.guide_roots_local[g]);
                pos[g][0] = root_w;
                vel[g][0] = Vec3::ZERO;

                // Symplectic prediction for free CVs
                for k in 1..cvs {
                    prev_pos[g][k] = pos[g][k];
                    let rel_v = vel[g][k] - wind;
                    let drag_acc = -rel_v * groom.material.drag * 1.6;
                    let acc = cfg.gravity + drag_acc;
                    vel[g][k] = (vel[g][k] + acc * h) * damp_factor;
                    pos[g][k] += vel[g][k] * h;
                }

                // XPBD stretch + 2-hop bending iterations
                for _ in 0..iters {
                    pos[g][0] = root_w;
                    // Distance stretch
                    for k in 0..(cvs - 1) {
                        let d = pos[g][k + 1] - pos[g][k];
                        let len = d.length();
                        if len > 1e-8 {
                            let corr = d * ((len - seg_lens[g][k]) / len);
                            if k == 0 {
                                pos[g][k + 1] -= corr;
                            } else {
                                pos[g][k] += corr * 0.5;
                                pos[g][k + 1] -= corr * 0.5;
                            }
                        }
                    }
                    // 2-hop bending stiffness
                    for k in 0..cvs.saturating_sub(2) {
                        let d = pos[g][k + 2] - pos[g][k];
                        let len = d.length();
                        if len > 1e-8 {
                            let c_err = len - bend_lens[g][k];
                            let w_sum = if k == 0 { 1.0 } else { 2.0 };
                            let scale = c_err / (w_sum + bend_alpha);
                            let corr = (d / len) * scale;
                            if k == 0 {
                                pos[g][k + 2] -= corr;
                            } else {
                                pos[g][k] += corr;
                                pos[g][k + 2] -= corr;
                            }
                        }
                    }
                    // Body sphere collision push-out
                    if cfg.collide_body {
                        for &(li, rad) in &body_links {
                            let center = poses[li].pos;
                            for k in 1..cvs {
                                let d = pos[g][k] - center;
                                let dist = d.length();
                                if dist < rad && dist > 1e-6 {
                                    pos[g][k] = center + d * (rad / dist);
                                }
                            }
                        }
                    }
                    // Floor clamp
                    if let Some(gz) = cfg.ground_z {
                        for k in 1..cvs {
                            if pos[g][k].z < gz + 0.01 {
                                pos[g][k].z = gz + 0.01;
                            }
                        }
                    }
                }

                for k in 1..cvs {
                    vel[g][k] = (pos[g][k] - prev_pos[g][k]) / h;
                }
            }
        }

        if step_fi >= warm_frames {
            guide_frames.push(pos.clone());
        }
    }

    if clip.looped && guide_frames.len() >= 2 {
        let last = guide_frames.len() - 1;
        guide_frames[last] = guide_frames[0].clone();
    }

    // Guide-driven clumped interpolation -> dense render strands (deterministic Fibonacci-like spread)
    let n_strands = groom.num_strands.max(n_guides);
    let mut frames = Vec::with_capacity(nf);

    // Precompute per-strand guide pair (g0, g1, alpha) + deterministic local radial jitter
    let mut strand_specs: Vec<(usize, usize, f64, Vec3)> = Vec::with_capacity(n_strands);
    for s in 0..n_strands {
        let u = if n_strands > 1 {
            (s as f64) / ((n_strands - 1) as f64)
        } else {
            0.5
        };
        let gf = u * ((n_guides - 1) as f64);
        let g0 = (gf.floor() as usize).min(n_guides - 1);
        let g1 = (g0 + 1).min(n_guides - 1);
        let alpha = (gf - g0 as f64).clamp(0.0, 1.0);
        // Deterministic pseudo-random offset around guide cross-section
        let h1 = ((s as f64 * 12.9898).sin() * 43_758.5453).fract();
        let h2 = ((s as f64 * 78.233).sin() * 24_634.6345).fract();
        let ang = h1 * std::f64::consts::TAU;
        let rad = 0.022 * (0.25 + 0.75 * h2.abs());
        let jitter = Vec3::new(rad * ang.cos(), rad * ang.sin(), rad * 0.4 * (h2 - 0.5));
        strand_specs.push((g0, g1, alpha, jitter));
    }

    for g_frame in &guide_frames {
        let mut flat = Vec::with_capacity(n_strands * cvs);
        for &(g0, g1, alpha, jitter) in &strand_specs {
            let nearest = if alpha < 0.5 { g0 } else { g1 };
            for k in 0..cvs {
                let v = (k as f64) / ((cvs - 1) as f64);
                let interp = g_frame[g0][k].lerp(g_frame[g1][k], alpha);
                let clump_target = g_frame[nearest][k];
                // Clump increases smoothly toward the strand tip while keeping scalp roots distributed
                let clump_w = groom.clump * (v * v);
                let base_p = interp.lerp(clump_target, clump_w);
                let spread_w = 1.0 - 0.85 * clump_w;
                flat.push(base_p + jitter * spread_w);
            }
        }
        frames.push(flat);
    }

    GroomTrack3D {
        groom_name: groom.name.clone(),
        num_strands: n_strands,
        cvs_per_strand: cvs,
        frames,
    }
}

/// Simulate all [`GroomCurves3D`] attached to `rig` over `clip` and return baked [`GroomTrack3D`]s.
#[must_use]
pub fn simulate_grooms_3d(
    rig: &RigGraph,
    clip: &Clip,
    cfg: &ClothSim3DConfig,
) -> Vec<GroomTrack3D> {
    rig.grooms
        .iter()
        .map(|g| solve_groom_one(rig, clip, g, cfg))
        .collect()
}
