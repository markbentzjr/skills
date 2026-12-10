//! 2D Müller / Macklin XPBD Cloth Physics Solver (`bonedry-solve::d2::cloth2d`).
//!
//! Solves 2D stretch distance constraints, 2D bending constraints, 2D triangle signed-area
//! preservation (preventing cloth fold-over/collapse in 2D), aerodynamic wind + travel slipstream
//! + flutter, 2D character body collider projection, ground contact, and periodic loop warm-up.

use bonedry_core::{Clip2D, ClothGarment2D, ClothTrack2D, Rig2D, Rot2, Shape2D, Transform2D, Vec2};
use std::collections::HashMap;
use std::f64::consts::PI;

/// Simulation parameters for 2D XPBD cloth.
#[derive(Debug, Clone)]
pub struct ClothSim2DConfig {
    pub gravity: Vec2,
    /// Ambient 2D wind velocity in `m/s` (canonical Y-up).
    pub wind: Vec2,
    /// Harmonic wind gust / billow amplitude in `m/s`.
    pub gust_amp: f64,
    /// Gust frequency in Hz.
    pub gust_hz: f64,
    pub substeps: usize,
    pub iterations: usize,
    pub collide_body: bool,
}

impl Default for ClothSim2DConfig {
    fn default() -> Self {
        Self {
            gravity: Vec2::new(0.0, -9.81),
            wind: Vec2::ZERO,
            gust_amp: 0.65,
            gust_hz: 1.0,
            substeps: 8,
            iterations: 6,
            collide_body: true,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Edge2D {
    a: usize,
    b: usize,
    rest_len: f64,
}

#[derive(Debug, Clone, Copy)]
struct AreaTri2D {
    a: usize,
    b: usize,
    c: usize,
    rest_area: f64,
}

#[derive(Debug, Clone, Copy)]
struct BodyCapsule2D {
    a: Vec2,
    b: Vec2,
    radius: f64,
}

fn closest_point_on_seg_2d(p: Vec2, a: Vec2, b: Vec2) -> Vec2 {
    let ab = b - a;
    let len_sq = ab.length_sq();
    if len_sq < 1e-12 {
        return a;
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    a + ab * t
}

fn extract_body_capsules_2d(rig: &Rig2D, poses: &[Transform2D], skip_link: Option<usize>) -> Vec<BodyCapsule2D> {
    let mut caps = Vec::new();
    for link in &rig.links {
        if Some(link.id.0) == skip_link {
            continue;
        }
        let lname = link.name.to_ascii_lowercase();
        if lname.contains("cape") || lname.contains("scarf") || lname.contains("arm") || lname.contains("forearm") {
            continue;
        }
        let tf = &poses[link.id.0];
        for col in &link.colliders {
            match col {
                Shape2D::Capsule { a, b, radius } => {
                    caps.push(BodyCapsule2D {
                        a: tf.transform_point(*a),
                        b: tf.transform_point(*b),
                        radius: *radius,
                    });
                }
                Shape2D::Circle { center, radius } => {
                    let c = tf.transform_point(*center);
                    caps.push(BodyCapsule2D { a: c, b: c, radius: *radius });
                }
                Shape2D::Rect { center, half_extents } => {
                    let c = tf.transform_point(*center);
                    let r = half_extents.x.min(half_extents.y);
                    caps.push(BodyCapsule2D { a: c, b: c, radius: r });
                }
                _ => {}
            }
        }
    }
    caps
}

fn build_constraints_2d(
    garment: &ClothGarment2D,
) -> (Vec<f64>, Vec<Edge2D>, Vec<Edge2D>, Vec<AreaTri2D>) {
    let n = garment.rest_positions.len();
    let mut mass = vec![0.0f64; n];
    let density = garment.material.density_kg_m2.max(0.02);

    let mut edge_opp: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    let mut area_tris = Vec::with_capacity(garment.triangles.len());

    for &[i0, i1, i2] in &garment.triangles {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        let p0 = garment.rest_positions[a];
        let p1 = garment.rest_positions[b];
        let p2 = garment.rest_positions[c];
        let signed_area = 0.5 * (p1 - p0).cross(p2 - p0);
        let area = signed_area.abs();
        let m_share = (area * density) / 3.0;
        mass[a] += m_share;
        mass[b] += m_share;
        mass[c] += m_share;
        if area > 1e-8 {
            area_tris.push(AreaTri2D { a, b, c, rest_area: signed_area });
        }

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
            stretch_edges.push(Edge2D { a: *u, b: *v, rest_len });
        }
        if opps.len() == 2 && opps[0] != opps[1] {
            let oa = opps[0];
            let ob = opps[1];
            let b_len = garment.rest_positions[oa].distance(garment.rest_positions[ob]);
            if b_len > 1e-6 {
                bend_edges.push(Edge2D { a: oa, b: ob, rest_len: b_len });
            }
        }
    }
    stretch_edges.sort_by_key(|e| (e.a, e.b));
    bend_edges.sort_by_key(|e| (e.a, e.b));

    (inv_mass, stretch_edges, bend_edges, area_tris)
}

fn solve_edge_xpbd_2d(pos: &mut [Vec2], inv_mass: &[f64], e: Edge2D, alpha_tilde: f64) {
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

/// Prevent 2D cloth triangles from collapsing or flipping inside-out during strong motion.
fn solve_area_xpbd_2d(pos: &mut [Vec2], inv_mass: &[f64], tri: AreaTri2D, alpha_tilde: f64) {
    let (wa, wb, wc) = (inv_mass[tri.a], inv_mass[tri.b], inv_mass[tri.c]);
    if wa + wb + wc <= 1e-12 {
        return;
    }
    let p0 = pos[tri.a];
    let p1 = pos[tri.b];
    let p2 = pos[tri.c];
    let cur_area = 0.5 * (p1 - p0).cross(p2 - p0);
    // Softly restore if area shrinks below 65% of rest area or inverts
    let target_min = tri.rest_area * 0.65;
    let need_fix = if tri.rest_area > 0.0 {
        cur_area < target_min
    } else {
        cur_area > target_min
    };
    if !need_fix {
        return;
    }
    let c_val = cur_area - target_min;
    // Gradients of 0.5 * ((p1 - p0) x (p2 - p0))
    let g0 = Vec2::new(p1.y - p2.y, p2.x - p1.x) * 0.5;
    let g1 = Vec2::new(p2.y - p0.y, p0.x - p2.x) * 0.5;
    let g2 = Vec2::new(p0.y - p1.y, p1.x - p0.x) * 0.5;
    let denom = wa * g0.length_sq() + wb * g1.length_sq() + wc * g2.length_sq() + alpha_tilde;
    if denom <= 1e-12 {
        return;
    }
    let dl = -c_val / denom;
    if wa > 0.0 {
        pos[tri.a] += g0 * (dl * wa);
    }
    if wb > 0.0 {
        pos[tri.b] += g1 * (dl * wb);
    }
    if wc > 0.0 {
        pos[tri.c] += g2 * (dl * wc);
    }
}

/// Simulate all [`ClothGarment2D`]s attached to `rig` over `clip` and populate `clip.cloth_tracks`.
pub fn simulate_cloth_2d(rig: &Rig2D, clip: &mut Clip2D, cfg: &ClothSim2DConfig) {
    if rig.cloths.is_empty() || clip.times.is_empty() {
        return;
    }
    let n_frames = clip.num_frames();
    let substeps = cfg.substeps.max(1);
    let iters = cfg.iterations.max(1);
    let dt_frame = (clip.duration / ((n_frames - 1).max(1) as f64)).max(1e-5);
    let h = dt_frame / (substeps as f64);

    // Character travel slipstream (walking +X creates trailing wind along -X)
    let travel_wind = Vec2::new(-clip.declared_speed_mps.unwrap_or(0.0), 0.0);

    let frame_poses: Vec<Vec<Transform2D>> = (0..n_frames)
        .map(|fi| clip.sample_all_links(rig, clip.times[fi]))
        .collect();

    let mut out_tracks = Vec::with_capacity(rig.cloths.len());

    for garment in &rig.cloths {
        let n_verts = garment.rest_positions.len();
        if n_verts == 0 {
            continue;
        }
        let (inv_mass, stretch_edges, bend_edges, area_tris) = build_constraints_2d(garment);
        let alpha_s = garment.material.stretch_compliance / (h * h);
        let alpha_b = garment.material.bend_compliance / (h * h);
        let alpha_area = 1e-3 / (h * h);
        let damp = (-garment.material.damping * h).exp();
        let attach_link = garment.pins.first().map(|p| p.link.0);

        let mut pos = garment.rest_positions.clone();
        let mut vel = vec![Vec2::ZERO; n_verts];
        for pin in &garment.pins {
            if pin.vertex < n_verts {
                pos[pin.vertex] = frame_poses[0][pin.link.0].transform_point(pin.local_offset);
            }
        }

        let warmup_cycles = if clip.looped { 2usize } else { 0usize };
        let step_frame = |fi_prev: usize,
                          fi_curr: usize,
                          t_base: f64,
                          pos: &mut Vec<Vec2>,
                          vel: &mut Vec<Vec2>| {
            let p_prev = &frame_poses[fi_prev];
            let p_curr = &frame_poses[fi_curr];
            for s in 0..substeps {
                let frac = ((s + 1) as f64) / (substeps as f64);
                let t_now = t_base + frac * dt_frame;

                let interp_poses: Vec<Transform2D> = p_prev
                    .iter()
                    .zip(p_curr.iter())
                    .map(|(a, b)| {
                        let a_ang = a.rot.angle();
                        let b_ang = b.rot.angle();
                        let da = bonedry_core::d2::angle_diff(a_ang, b_ang);
                        Transform2D {
                            pos: a.pos.lerp(b.pos, frac),
                            rot: Rot2::from_angle(a_ang + da * frac),
                            scale: a.scale.lerp(b.scale, frac),
                            shear: a.shear.lerp(b.shear, frac),
                        }
                    })
                    .collect();
                let capsules = if cfg.collide_body {
                    extract_body_capsules_2d(rig, &interp_poses, attach_link)
                } else {
                    Vec::new()
                };

                let gust_omega = if clip.looped {
                    2.0 * PI * (cfg.gust_hz * clip.duration).round().max(1.0) / clip.duration
                } else {
                    2.0 * PI * cfg.gust_hz
                };

                let prev_pos = pos.clone();
                for i in 0..n_verts {
                    if inv_mass[i] <= 0.0 {
                        continue;
                    }
                    let v_coord = garment.uvs.get(i).map(|uv| uv[1] as f64).unwrap_or(0.5);
                    let wave = (gust_omega * t_now - v_coord * 3.2).sin();
                    let v_wind = cfg.wind
                        + travel_wind * (0.45 + 0.85 * v_coord)
                        + Vec2::new(
                            -cfg.gust_amp * (0.35 + 0.65 * wave.abs()) * v_coord,
                            0.45 * cfg.gust_amp * wave * v_coord,
                        );
                    let v_rel = vel[i] - v_wind;
                    let drag_acc = v_rel * (-garment.material.drag * (1.2 + v_rel.length()));
                    let acc = cfg.gravity + drag_acc;
                    vel[i] += acc * h;
                    pos[i] += vel[i] * h;
                }

                for pin in &garment.pins {
                    if pin.vertex < n_verts {
                        pos[pin.vertex] = interp_poses[pin.link.0].transform_point(pin.local_offset);
                    }
                }

                let thick = garment.material.thickness;
                for _ in 0..iters {
                    for &e in &stretch_edges {
                        solve_edge_xpbd_2d(pos, &inv_mass, e, alpha_s);
                    }
                    for &e in &bend_edges {
                        solve_edge_xpbd_2d(pos, &inv_mass, e, alpha_b);
                    }
                    for &tri in &area_tris {
                        solve_area_xpbd_2d(pos, &inv_mass, tri, alpha_area);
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
                                let q = closest_point_on_seg_2d(pos[i], cap.a, cap.b);
                                let diff = pos[i] - q;
                                let d = diff.length();
                                let min_d = cap.radius + thick;
                                if d < min_d {
                                    let nrm = if d > 1e-8 { diff / d } else { Vec2::new(-1.0, 0.0) };
                                    pos[i] = q + nrm * min_d;
                                }
                            }
                        }
                    }
                    if let Some(gy) = rig.ground_y {
                        let min_y = gy + thick;
                        for i in 0..n_verts {
                            if inv_mass[i] > 0.0 && pos[i].y < min_y {
                                pos[i].y = min_y;
                                let dx = pos[i].x - prev_pos[i].x;
                                pos[i].x -= dx * (garment.material.friction * 0.5).clamp(0.0, 0.85);
                            }
                        }
                    }
                }

                for i in 0..n_verts {
                    if inv_mass[i] > 0.0 {
                        vel[i] = ((pos[i] - prev_pos[i]) / h) * damp;
                    } else {
                        vel[i] = Vec2::ZERO;
                    }
                }
            }
        };

        for _ in 0..warmup_cycles {
            for fi in 1..n_frames {
                step_frame(fi - 1, fi, clip.times[fi - 1], &mut pos, &mut vel);
            }
        }

        let mut frames = Vec::with_capacity(n_frames);
        frames.push(pos.clone());
        for fi in 1..n_frames {
            step_frame(fi - 1, fi, clip.times[fi - 1], &mut pos, &mut vel);
            frames.push(pos.clone());
        }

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

        out_tracks.push(ClothTrack2D {
            garment_name: garment.name.clone(),
            frames,
        });
    }

    clip.cloth_tracks = out_tracks;
}
