//! Seamless Velocity-Matched Animated → Articulated XPBD Ragdoll Collapse (`ragdoll_death`)
//! for both 3D (`RigGraph`/`Clip`) and 2D (`Rig2D`/`Clip2D`).

use bonedry_core::{
    AnimEvent, Clip, Clip2D, LinkId, LinkTrack, LinkTrack2D, Quat, Rig2D, RigGraph, Vec2, Vec3,
};

/// Transition an animated 3D clip seamlessly into live articulated XPBD ragdoll collapse at `trigger_time`,
/// preserving incoming bone velocities, applying knockback `impulse`, and resolving joint + ground constraints.
#[must_use]
pub fn generate_ragdoll_death_3d(
    rig: &RigGraph,
    src_clip: &Clip,
    trigger_time: f64,
    extra_duration: f64,
    impulse: Vec3,
    name: impl Into<String>,
) -> Clip {
    let fps = src_clip.fps.max(24.0);
    let dt_frame = 1.0 / fps;
    let trig = trigger_time.clamp(0.0, src_clip.duration);
    let total_dur = (trig + extra_duration.max(0.5)).max(0.6);
    let mut out = Clip::new(name, total_dur, fps, false);
    let nf = out.num_frames();
    let n_links = rig.links.len();

    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(nf),
            rotations: Vec::with_capacity(nf),
            scales: Vec::with_capacity(nf),
        })
        .collect();

    // Precompute rest bone segment lengths & local directions for XPBD distance/orientation projection
    let mut bone_edges: Vec<(usize, usize, f64, Vec3, Quat)> = Vec::new();
    for j in &rig.joints {
        if !j.is_loop_closure {
            let p = j.parent.0;
            let c = j.child.0;
            let rest_d = rig.links[c].rest_world.pos - rig.links[p].rest_world.pos;
            let len = rest_d.length().max(0.05);
            bone_edges.push((p, c, len, rest_d / len, rig.links[p].rest_world.rot));
        }
    }

    // Dynamic particle state initialized at trigger frame
    let mut pos: Vec<Vec3> = vec![Vec3::ZERO; n_links];
    let mut vel: Vec<Vec3> = vec![Vec3::ZERO; n_links];
    let mut rot: Vec<Quat> = vec![Quat::IDENTITY; n_links];
    let mut sim_started = false;
    let mut thud_emitted = false;
    let gravity = Vec3::new(0.0, 0.0, -9.81);
    let floor_z = 0.06;
    let impulse_dur = 0.10_f64;

    for (fi, &t) in out.times.iter().enumerate() {
        if t <= trig + 1e-6 {
            for (li, l) in rig.links.iter().enumerate() {
                let tf = src_clip.sample_link_pose(l.id, t).unwrap_or(l.rest_world);
                pos[li] = tf.pos;
                rot[li] = if let Some(&prev_q) = tracks[li].rotations.last() {
                    if tf.rot.dot(prev_q) < 0.0 {
                        Quat::from_xyzw(-tf.rot.x, -tf.rot.y, -tf.rot.z, -tf.rot.w)
                    } else {
                        tf.rot
                    }
                } else {
                    tf.rot
                };
                tracks[li].positions.push(tf.pos);
                tracks[li].rotations.push(rot[li]);
                tracks[li].scales.push(tf.scale);
            }
            continue;
        }

        if !sim_started {
            sim_started = true;
            // Extract exact incoming finite-difference linear velocities at `trig`
            let t_prev = (trig - dt_frame).max(0.0);
            let h = (trig - t_prev).max(1e-3);
            for (li, l) in rig.links.iter().enumerate() {
                let p_cur = src_clip.sample_link_pose(l.id, trig).unwrap_or(l.rest_world).pos;
                let p_prv = src_clip.sample_link_pose(l.id, t_prev).unwrap_or(l.rest_world).pos;
                vel[li] = (p_cur - p_prv) / h;
            }
            out.events.push(AnimEvent {
                time: t,
                name: "sfx_ragdoll_collapse".into(),
                value: None,
            });
        }

        // Substepped XPBD articulated particle dynamics with C^2 bell-shaped knockback force
        let substeps = 10usize;
        let frame_dt = (t - out.times[fi - 1]).max(1e-4);
        let dt = frame_dt / (substeps as f64);
        let t_base = out.times[fi - 1];
        for step_i in 0..substeps {
            let t_sub = t_base + (step_i as f64 + 0.5) * dt;
            let elapsed = t_sub - trig;
            let force_scale = if elapsed > 0.0 && elapsed < impulse_dur {
                // Smooth raised-cosine pulse whose integral over [0, impulse_dur] equals 1.0
                let s = elapsed / impulse_dur;
                (1.0 - (2.0 * std::f64::consts::PI * s).cos()) / impulse_dur
            } else {
                0.0
            };
            let prev = pos.clone();
            for (li, l) in rig.links.iter().enumerate() {
                let w_imp = if l.name.contains("chest") || l.name.contains("head") || l.name.contains("spine") {
                    1.25
                } else if l.name.contains("foot") {
                    0.18
                } else {
                    0.80
                };
                vel[li] += (gravity + impulse * (w_imp * force_scale)) * dt;
                vel[li] *= (1.0 - 0.95 * dt).max(0.0);
                pos[li] += vel[li] * dt;
            }
            // Project joint bone-length constraints (5 Gauss-Seidel iterations)
            for _ in 0..5 {
                for &(p, c, len, _, _) in &bone_edges {
                    let delta = pos[c] - pos[p];
                    let d = delta.length().max(1e-6);
                    let corr = delta * ((d - len) / d) * 0.5;
                    pos[p] += corr;
                    pos[c] -= corr;
                }
                // Ground plane contact with realistic Coulomb friction (prevents post-collapse skating)
                for (li, l) in rig.links.iter().enumerate() {
                    if pos[li].z < floor_z {
                        pos[li].z = floor_z;
                        let keep = if l.name.contains("foot") { 0.05 } else { 0.45 };
                        let dx = pos[li].x - prev[li].x;
                        let dy = pos[li].y - prev[li].y;
                        pos[li].x = prev[li].x + dx * keep;
                        pos[li].y = prev[li].y + dy * keep;
                    }
                }
            }
            for li in 0..n_links {
                vel[li] = (pos[li] - prev[li]) / dt;
                if pos[li].z <= floor_z + 1e-3 && vel[li].z < 0.0 {
                    vel[li].z = -vel[li].z * 0.05;
                }
            }
        }

        // Reconstruct bone orientations smoothly from solved child segment directions
        for &(p, c, _, rest_dir, rest_rot) in &bone_edges {
            let cur_dir = (pos[c] - pos[p]).normalize_or_zero();
            if cur_dir.length_sq() > 1e-4 {
                rot[p] = Quat::from_rotation_arc(rest_dir, cur_dir).mul(rest_rot).normalize();
            }
        }
        // Propagate parent orientation to leaf links
        for &(p, c, _, _, _) in &bone_edges {
            if !bone_edges.iter().any(|&(pp, _, _, _, _)| pp == c) {
                let p_dq = rot[p].mul(rig.links[p].rest_world.rot.conjugate()).normalize();
                rot[c] = p_dq.mul(rig.links[c].rest_world.rot).normalize();
            }
        }
        // Enforce continuous quaternion hemisphere across frames (prevents QUAT_HEMISPHERE_FLIP)
        for li in 0..n_links {
            if let Some(&prev_q) = tracks[li].rotations.last() {
                if rot[li].dot(prev_q) < 0.0 {
                    rot[li] = Quat::from_xyzw(-rot[li].x, -rot[li].y, -rot[li].z, -rot[li].w);
                }
            }
        }

        if !thud_emitted {
            if let Some(ch) = rig.link_id("chest").or_else(|| rig.link_id("pelvis")) {
                if pos[ch.0].z <= floor_z + 0.10 {
                    thud_emitted = true;
                    out.events.push(AnimEvent {
                        time: t,
                        name: "sfx_body_thud".into(),
                        value: None,
                    });
                }
            }
        }

        for li in 0..n_links {
            tracks[li].positions.push(pos[li]);
            tracks[li].rotations.push(rot[li]);
            tracks[li].scales.push(Vec3::ONE);
        }
    }

    // Preserve pre-trigger events from source clip
    for ev in &src_clip.events {
        if ev.time <= trig {
            out.events.push(ev.clone());
        }
    }
    out.link_tracks = tracks;
    crate::polish::apply_motion_polish_3d(rig, &mut out, 2);
    out
}

/// Transition an animated 2D clip seamlessly into live articulated 2D XPBD ragdoll collapse at `trigger_time`.
#[must_use]
pub fn generate_ragdoll_death_2d(
    rig: &Rig2D,
    src_clip: &Clip2D,
    trigger_time: f64,
    extra_duration: f64,
    impulse: Vec2,
    name: impl Into<String>,
) -> Clip2D {
    let fps = src_clip.fps.max(24.0);
    let dt_frame = 1.0 / fps;
    let trig = trigger_time.clamp(0.0, src_clip.duration);
    let total_dur = (trig + extra_duration.max(0.5)).max(0.6);
    let mut out = Clip2D::new(name, total_dur, fps, false);
    out.is_physics_sim = true;
    let nf = out.num_frames();
    let n_links = rig.links.len();

    let mut tracks: Vec<LinkTrack2D> = rig
        .links
        .iter()
        .map(|l| LinkTrack2D {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(nf),
            angles: Vec::with_capacity(nf),
            scales: Vec::with_capacity(nf),
            shears: Vec::with_capacity(nf),
        })
        .collect();

    let mut bone_edges: Vec<(usize, usize, f64)> = Vec::new();
    for j in &rig.joints {
        if !j.is_loop_closure {
            let p = j.parent.0;
            let c = j.child.0;
            let len = (rig.links[c].rest_world.pos - rig.links[p].rest_world.pos)
                .length()
                .max(0.06);
            bone_edges.push((p, c, len));
        }
    }

    let mut pos: Vec<Vec2> = vec![Vec2::ZERO; n_links];
    let mut vel: Vec<Vec2> = vec![Vec2::ZERO; n_links];
    let mut ang: Vec<f64> = vec![0.0; n_links];
    let mut sim_started = false;
    let mut thud_emitted = false;
    let gravity = rig.gravity;
    let floor_y = rig.ground_y.unwrap_or(0.0) + 0.05;

    for (fi, &t) in out.times.iter().enumerate() {
        if t <= trig + 1e-6 {
            for (li, l) in rig.links.iter().enumerate() {
                let tf = src_clip.sample_link_pose(l.id, t).unwrap_or(l.rest_world);
                pos[li] = tf.pos;
                ang[li] = tf.rot.angle();
                tracks[li].positions.push(tf.pos);
                tracks[li].angles.push(tf.rot.angle());
                tracks[li].scales.push(tf.scale);
                tracks[li].shears.push(tf.shear);
            }
            continue;
        }

        if !sim_started {
            sim_started = true;
            let t_prev = (trig - dt_frame).max(0.0);
            let h = (trig - t_prev).max(1e-3);
            for (li, l) in rig.links.iter().enumerate() {
                let p_cur = src_clip.sample_link_pose(l.id, trig).unwrap_or(l.rest_world).pos;
                let p_prv = src_clip.sample_link_pose(l.id, t_prev).unwrap_or(l.rest_world).pos;
                let w_imp = if l.name.contains("torso") || l.name.contains("head") {
                    1.25
                } else if l.name.contains("foot") {
                    0.25
                } else {
                    0.80
                };
                vel[li] = (p_cur - p_prv) / h + impulse * w_imp;
            }
            out.events.push(AnimEvent {
                time: t,
                name: "sfx_ragdoll_collapse".into(),
                value: None,
            });
        }

        let substeps = 10usize;
        let dt = (t - out.times[fi - 1]).max(1e-4) / (substeps as f64);
        for _ in 0..substeps {
            let prev = pos.clone();
            for li in 0..n_links {
                vel[li] += gravity * dt;
                vel[li] *= (1.0 - 0.85 * dt).max(0.0);
                pos[li] += vel[li] * dt;
            }
            for _ in 0..5 {
                for &(p, c, len) in &bone_edges {
                    let delta = pos[c] - pos[p];
                    let d = delta.length().max(1e-6);
                    let corr = delta * ((d - len) / d) * 0.5;
                    pos[p] += corr;
                    pos[c] -= corr;
                }
                for li in 0..n_links {
                    if pos[li].y < floor_y {
                        pos[li].y = floor_y;
                        let dx = pos[li].x - prev[li].x;
                        pos[li].x = prev[li].x + dx * 0.65;
                    }
                }
            }
            for li in 0..n_links {
                vel[li] = (pos[li] - prev[li]) / dt;
                if pos[li].y <= floor_y + 1e-3 && vel[li].y < 0.0 {
                    vel[li].y = -vel[li].y * 0.12;
                }
            }
        }

        // Recompute link angles from solved parent->child bone directions
        let mut set_ang = vec![false; n_links];
        for &(p, c, _) in &bone_edges {
            let d = pos[c] - pos[p];
            if d.length_sq() > 1e-5 {
                ang[p] = d.y.atan2(d.x);
                set_ang[p] = true;
            }
        }
        for &(p, c, _) in &bone_edges {
            if !set_ang[c] {
                let d_rel = rig.links[c].rest_world.rot.angle() - rig.links[p].rest_world.rot.angle();
                ang[c] = ang[p] + d_rel;
            }
        }

        if !thud_emitted {
            let check = rig.link_id("torso").unwrap_or(LinkId(0));
            if pos[check.0].y <= floor_y + 0.12 {
                thud_emitted = true;
                out.events.push(AnimEvent {
                    time: t,
                    name: "sfx_body_thud".into(),
                    value: None,
                });
            }
        }

        for li in 0..n_links {
            tracks[li].positions.push(pos[li]);
            tracks[li].angles.push(ang[li]);
            tracks[li].scales.push(Vec2::ONE);
            tracks[li].shears.push(Vec2::ZERO);
        }
    }

    for ev in &src_clip.events {
        if ev.time <= trig {
            out.events.push(ev.clone());
        }
    }
    out.link_tracks = tracks;
    out
}
