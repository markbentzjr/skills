//! 3D Müller / Macklin XPBD Cloth Physics Solver (`bonedry-solve::cloth3d`).
//!
//! Solves stretch distance constraints, isometric cross-hinge bending constraints, aerodynamic
//! triangle drag/lift + wind gusts + travel slipstream, 3D character body capsule collisions with
//! Coulomb friction, ground-plane collisions, and periodic warm-up for seamless looped clips.

use bonedry_core::{Clip, ClothGarment3D, ClothTrack3D, RigGraph, Transform, Vec3};
use std::collections::HashMap;
use std::f64::consts::PI;

/// Simulation parameters for 3D XPBD cloth.
#[derive(Debug, Clone)]
pub struct ClothSim3DConfig {
    pub gravity: Vec3,
    /// Ambient world wind velocity in `m/s` (canonical Z-up).
    pub wind: Vec3,
    /// Peak harmonic gust amplitude in `m/s`.
    pub gust_amp: f64,
    /// Gust frequency in Hz.
    pub gust_hz: f64,
    pub substeps: usize,
    pub iterations: usize,
    pub collide_body: bool,
    pub ground_z: Option<f64>,
}

impl Default for ClothSim3DConfig {
    fn default() -> Self {
        Self {
            gravity: Vec3::new(0.0, 0.0, -9.81),
            wind: Vec3::ZERO,
            gust_amp: 0.45,
            gust_hz: 1.0,
            substeps: 8,
            iterations: 6,
            collide_body: true,
            ground_z: Some(0.0),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct EdgeConstraint {
    a: usize,
    b: usize,
    rest_len: f64,
}

#[derive(Debug, Clone, Copy)]
struct BodyCapsule3D {
    a: Vec3,
    b: Vec3,
    radius: f64,
}

fn closest_point_on_segment_3d(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let ab = b - a;
    let len_sq = ab.length_sq();
    if len_sq < 1e-12 {
        return a;
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    a + ab * t
}

fn extract_body_capsules_3d(rig: &RigGraph, poses: &[Transform]) -> Vec<BodyCapsule3D> {
    let mut caps = Vec::with_capacity(rig.links.len());
    for link in &rig.links {
        let tf = &poses[link.id.0];
        let lname = link.name.to_ascii_lowercase();
        if lname.contains("tail") || lname.contains("cape") {
            continue;
        }
        if let Some(tail_local) = link.bone_tail_local {
            let a = tf.pos;
            let b = tf.transform_point(tail_local);
            let r = if lname.contains("chest") || lname.contains("spine") || lname.contains("torso") {
                0.105
            } else if lname.contains("pelvis") {
                0.115
            } else if lname.contains("head") {
                0.095
            } else if lname.contains("thigh") {
                0.068
            } else if lname.contains("shin") {
                0.052
            } else if lname.contains("arm") {
                0.048
            } else {
                0.042
            };
            caps.push(BodyCapsule3D { a, b, radius: r });
        } else if let Some(ref mesh) = link.mesh {
            let bb = mesh.aabb();
            let c = tf.transform_point(bb.center());
            let ext = bb.max - bb.min;
            let r = (0.35 * ext.x.min(ext.y).min(ext.z)).max(0.03);
            caps.push(BodyCapsule3D { a: c, b: c, radius: r });
        }
    }
    caps
}

fn build_constraints_3d(garment: &ClothGarment3D) -> (Vec<f64>, Vec<EdgeConstraint>, Vec<EdgeConstraint>) {
    let n = garment.rest_positions.len();
    let mut mass = vec![0.0f64; n];
    let density = garment.material.density_kg_m2.max(0.02);

    // Map undirected edge (min, max) -> opposite vertices of incident triangles
    let mut edge_opp: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for &[i0, i1, i2] in &garment.triangles {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        let p0 = garment.rest_positions[a];
        let p1 = garment.rest_positions[b];
        let p2 = garment.rest_positions[c];
        let area = 0.5 * (p1 - p0).cross(p2 - p0).length();
        let m_share = (area * density) / 3.0;
        mass[a] += m_share;
        mass[b] += m_share;
        mass[c] += m_share;

        for (u, v, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
            let key = if u < v { (u, v) } else { (v, u) };
            edge_opp.entry(key).or_default().push(opp);
        }
    }

    let mut inv_mass: Vec<f64> = mass
        .into_iter()
        .map(|m| if m > 1e-9 { 1.0 / m } else { 1.0 / 0.005 })
        .collect();
    for pin in &garment.pins {
        if pin.vertex < n {
            inv_mass[pin.vertex] = 0.0;
        }
    }

    let mut stretch_edges = Vec::with_capacity(edge_opp.len());
    let mut bend_edges = Vec::new();
    for ((u, v), opps) in &edge_opp {
        let rest_len = garment.rest_positions[*u].distance(garment.rest_positions[*v]);
        if rest_len > 1e-6 {
            stretch_edges.push(EdgeConstraint { a: *u, b: *v, rest_len });
        }
        if opps.len() == 2 && opps[0] != opps[1] {
            let oa = opps[0];
            let ob = opps[1];
            let b_len = garment.rest_positions[oa].distance(garment.rest_positions[ob]);
            if b_len > 1e-6 {
                bend_edges.push(EdgeConstraint { a: oa, b: ob, rest_len: b_len });
            }
        }
    }
    stretch_edges.sort_by_key(|e| (e.a, e.b));
    bend_edges.sort_by_key(|e| (e.a, e.b));

    (inv_mass, stretch_edges, bend_edges)
}

fn solve_edge_xpbd_3d(
    pos: &mut [Vec3],
    inv_mass: &[f64],
    e: EdgeConstraint,
    alpha_tilde: f64,
) {
    let wa = inv_mass[e.a];
    let wb = inv_mass[e.b];
    let w_sum = wa + wb;
    if w_sum <= 1e-12 {
        return;
    }
    let d = pos[e.b] - pos[e.a];
    let len = d.length();
    if len <= 1e-9 {
        return;
    }
    let c = len - e.rest_len;
    let dl = -c / (w_sum + alpha_tilde);
    let corr = (d / len) * dl;
    if wa > 0.0 {
        pos[e.a] -= corr * wa;
    }
    if wb > 0.0 {
        pos[e.b] += corr * wb;
    }
}

/// Simulate all [`ClothGarment3D`]s attached to `rig` over `clip` and populate `clip.cloth_tracks`.
pub fn simulate_cloth_3d(rig: &RigGraph, clip: &mut Clip, cfg: &ClothSim3DConfig) {
    if rig.cloths.is_empty() || clip.times.is_empty() {
        return;
    }
    let n_frames = clip.num_frames();
    let substeps = cfg.substeps.max(1);
    let iters = cfg.iterations.max(1);
    let dt_frame = (clip.duration / ((n_frames - 1).max(1) as f64)).max(1e-5);
    let h = dt_frame / (substeps as f64);

    // Character travel slipstream (walking +X creates apparent wind along -X!)
    let travel_wind = Vec3::new(-clip.declared_speed_mps.unwrap_or(0.0), 0.0, 0.0);

    // Pre-sample rig poses for every clip frame
    let frame_poses: Vec<Vec<Transform>> = (0..n_frames)
        .map(|fi| clip.sample_all_links(rig, clip.times[fi]))
        .collect();

    let mut out_tracks = Vec::with_capacity(rig.cloths.len());

    for garment in &rig.cloths {
        let n_verts = garment.rest_positions.len();
        if n_verts == 0 {
            continue;
        }
        let (inv_mass, stretch_edges, bend_edges) = build_constraints_3d(garment);
        let alpha_s = garment.material.stretch_compliance / (h * h);
        let alpha_b = garment.material.bend_compliance / (h * h);
        let damp = (-garment.material.damping * h).exp();
        let rho_air = 1.225;

        // Initialize particles at frame 0 pin-aligned pose
        let mut pos = garment.rest_positions.clone();
        let mut vel = vec![Vec3::ZERO; n_verts];
        for pin in &garment.pins {
            if pin.vertex < n_verts {
                pos[pin.vertex] = frame_poses[0][pin.link.0].transform_point(pin.local_offset);
            }
        }

        let warmup_cycles = if clip.looped { 2usize } else { 0usize };
        let step_frame = |fi_prev: usize,
                          fi_curr: usize,
                          t_base: f64,
                          pos: &mut Vec<Vec3>,
                          vel: &mut Vec<Vec3>| {
            let p_prev = &frame_poses[fi_prev];
            let p_curr = &frame_poses[fi_curr];
            for s in 0..substeps {
                let frac = ((s + 1) as f64) / (substeps as f64);
                let t_now = t_base + frac * dt_frame;

                // Interpolated link poses for pins & body capsules
                let interp_poses: Vec<Transform> = p_prev
                    .iter()
                    .zip(p_curr.iter())
                    .map(|(a, b)| Transform {
                        pos: a.pos.lerp(b.pos, frac),
                        rot: a.rot.slerp(b.rot, frac),
                        scale: a.scale.lerp(b.scale, frac),
                    })
                    .collect();
                let capsules = if cfg.collide_body {
                    extract_body_capsules_3d(rig, &interp_poses)
                } else {
                    Vec::new()
                };

                // Ambient wind + periodic gust + travel slipstream
                let gust_omega = if clip.looped {
                    2.0 * PI * (cfg.gust_hz * clip.duration).round().max(1.0) / clip.duration
                } else {
                    2.0 * PI * cfg.gust_hz
                };
                let gust_x = cfg.gust_amp * (gust_omega * t_now).sin();
                let gust_y = 0.45 * cfg.gust_amp * (gust_omega * t_now * 1.5 + 0.9).cos();
                let v_wind = cfg.wind + travel_wind + Vec3::new(gust_x, gust_y, 0.15 * gust_x);

                // Compute per-vertex forces (gravity + aerodynamic drag & lift on faces)
                let mut forces = vec![Vec3::ZERO; n_verts];
                for i in 0..n_verts {
                    if inv_mass[i] > 0.0 {
                        forces[i] += cfg.gravity / inv_mass[i];
                    }
                }
                for &[i0, i1, i2] in &garment.triangles {
                    let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
                    let e1 = pos[b] - pos[a];
                    let e2 = pos[c] - pos[a];
                    let cross = e1.cross(e2);
                    let area2 = cross.length();
                    if area2 < 1e-10 {
                        continue;
                    }
                    let normal = cross / area2;
                    let area = 0.5 * area2;
                    let v_tri = (vel[a] + vel[b] + vel[c]) / 3.0;
                    let v_rel = v_tri - v_wind;
                    let speed = v_rel.length();
                    if speed > 1e-6 {
                        let vn = v_rel.dot(normal);
                        let f_drag = normal * (-0.5 * rho_air * area * garment.material.drag * vn * speed);
                        let f_lift = (v_rel - normal * vn) * (-0.25 * rho_air * area * garment.material.lift * speed);
                        let f_share = (f_drag + f_lift) / 3.0;
                        forces[a] += f_share;
                        forces[b] += f_share;
                        forces[c] += f_share;
                    }
                }

                // Predict positions
                let prev_pos = pos.clone();
                for i in 0..n_verts {
                    if inv_mass[i] > 0.0 {
                        vel[i] += forces[i] * (inv_mass[i] * h);
                        pos[i] += vel[i] * h;
                    }
                }

                // Project pins
                for pin in &garment.pins {
                    if pin.vertex < n_verts {
                        pos[pin.vertex] = interp_poses[pin.link.0].transform_point(pin.local_offset);
                    }
                }

                // XPBD constraint iterations + body capsule & ground collision projection
                let thick = garment.material.thickness;
                for _ in 0..iters {
                    for &e in &stretch_edges {
                        solve_edge_xpbd_3d(pos, &inv_mass, e, alpha_s);
                    }
                    for &e in &bend_edges {
                        solve_edge_xpbd_3d(pos, &inv_mass, e, alpha_b);
                    }
                    for pin in &garment.pins {
                        if pin.vertex < n_verts {
                            pos[pin.vertex] = interp_poses[pin.link.0].transform_point(pin.local_offset);
                        }
                    }
                    if !capsules.is_empty() {
                        for i in 0..n_verts {
                            if inv_mass[i] <= 0.0 {
                                continue;
                            }
                            for cap in &capsules {
                                let q = closest_point_on_segment_3d(pos[i], cap.a, cap.b);
                                let diff = pos[i] - q;
                                let d = diff.length();
                                let min_d = cap.radius + thick;
                                if d < min_d {
                                    let nrm = if d > 1e-8 {
                                        diff / d
                                    } else {
                                        Vec3::new(-1.0, 0.0, 0.0)
                                    };
                                    pos[i] = q + nrm * min_d;
                                    // Tangential Coulomb friction
                                    let dp = pos[i] - prev_pos[i];
                                    let tan = dp - nrm * dp.dot(nrm);
                                    pos[i] -= tan * (garment.material.friction * 0.25).clamp(0.0, 0.5);
                                }
                            }
                        }
                    }
                    if let Some(gz) = cfg.ground_z {
                        let min_z = gz + thick;
                        for i in 0..n_verts {
                            if inv_mass[i] > 0.0 && pos[i].z < min_z {
                                pos[i].z = min_z;
                                let dx = pos[i].x - prev_pos[i].x;
                                let dy = pos[i].y - prev_pos[i].y;
                                let f = (garment.material.friction * 0.5).clamp(0.0, 0.85);
                                pos[i].x -= dx * f;
                                pos[i].y -= dy * f;
                            }
                        }
                    }
                }

                // Velocity update with exponential damping
                for i in 0..n_verts {
                    if inv_mass[i] > 0.0 {
                        vel[i] = ((pos[i] - prev_pos[i]) / h) * damp;
                    } else {
                        vel[i] = Vec3::ZERO;
                    }
                }
            }
        };

        // Periodic warm-up cycles for looped animations
        for _ in 0..warmup_cycles {
            for fi in 1..n_frames {
                step_frame(fi - 1, fi, clip.times[fi - 1], &mut pos, &mut vel);
            }
        }

        // Record actual clip frames
        let mut frames = Vec::with_capacity(n_frames);
        frames.push(pos.clone());
        for fi in 1..n_frames {
            step_frame(fi - 1, fi, clip.times[fi - 1], &mut pos, &mut vel);
            frames.push(pos.clone());
        }

        // Seamless periodic loop closure blend (eliminates any tiny chaotic cloth flutter mismatch)
        if clip.looped && n_frames >= 2 {
            let f0 = frames[0].clone();
            let flast = frames[n_frames - 1].clone();
            for (fi, frame) in frames.iter_mut().enumerate() {
                let u = (fi as f64) / ((n_frames - 1) as f64);
                let s = u * u * (3.0 - 2.0 * u);
                for i in 0..n_verts {
                    if inv_mass[i] > 0.0 {
                        frame[i] -= (flast[i] - f0[i]) * s;
                    }
                }
            }
        }

        out_tracks.push(ClothTrack3D {
            garment_name: garment.name.clone(),
            frames,
        });
    }

    clip.cloth_tracks = out_tracks;
}
