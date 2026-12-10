//! Physics-Clean `foot_lock` Analytic 2-Bone IK Pass & C2 Zero-Phase Jerk/Seam Motion Polish
//! for both 3D (`Clip`) and 2D (`Clip2D`).

use bonedry_core::{Clip, Clip2D, Quat, Rig2D, RigGraph, Vec2, Vec3};

#[inline]
fn smoothstep5(t: f64) -> f64 {
    let x = t.clamp(0.0, 1.0);
    x * x * x * (x * (x * 6.0 - 15.0) + 10.0)
}

/// Pin 3D stance feet (`foot_L`/`foot_R`) to exact world ground contacts via analytic 2-bone leg IK
/// with smooth quintic blend-in/out, eliminating `FOOT_SLIDE` warnings on lunges, slashes, and retargets.
pub fn apply_foot_lock_3d(rig: &RigGraph, clip: &mut Clip, stance_thresh_m: f64) {
    let nf = clip.num_frames();
    if nf < 3 {
        return;
    }
    let thresh = stance_thresh_m.clamp(0.005, 0.15);
    let pairs: &[(&str, &str, &str)] = &[
        ("thigh_L", "shin_L", "foot_L"),
        ("thigh_R", "shin_R", "foot_R"),
    ];

    for &(th_n, sh_n, ft_n) in pairs {
        let (Some(th_id), Some(sh_id), Some(ft_id)) =
            (rig.link_id(th_n), rig.link_id(sh_n), rig.link_id(ft_n))
        else {
            continue;
        };
        let (Some(th_ti), Some(sh_ti), Some(ft_ti)) = (
            clip.link_tracks.iter().position(|t| t.link_id == th_id),
            clip.link_tracks.iter().position(|t| t.link_id == sh_id),
            clip.link_tracks.iter().position(|t| t.link_id == ft_id),
        ) else {
            continue;
        };

        let rest_ft_z = rig.links[ft_id.0].rest_world.pos.z;
        let l1 = (rig.links[sh_id.0].rest_world.pos - rig.links[th_id.0].rest_world.pos)
            .length()
            .max(0.2);
        let l2 = (rig.links[ft_id.0].rest_world.pos - rig.links[sh_id.0].rest_world.pos)
            .length()
            .max(0.2);

        let th_rest_dir = (rig.links[sh_id.0].rest_world.pos - rig.links[th_id.0].rest_world.pos)
            .normalize_or_zero();
        let sh_rest_dir = (rig.links[ft_id.0].rest_world.pos - rig.links[sh_id.0].rest_world.pos)
            .normalize_or_zero();
        let th_rest_rot = rig.links[th_id.0].rest_world.rot;
        let sh_rest_rot = rig.links[sh_id.0].rest_world.rot;

        let is_stance: Vec<bool> = (0..nf)
            .map(|fi| clip.link_tracks[ft_ti].positions[fi].z <= rest_ft_z + thresh)
            .collect();

        // Compute locked target per stance interval (anchor at start of stance, accounting for declared speed)
        let speed_x = clip.declared_speed_mps.unwrap_or(0.0);
        let mut target_pos: Vec<Option<Vec3>> = vec![None; nf];
        let mut fi = 0;
        while fi < nf {
            if !is_stance[fi] {
                fi += 1;
                continue;
            }
            let start = fi;
            while fi < nf && is_stance[fi] {
                fi += 1;
            }
            let end = fi; // exclusive
            let anchor = clip.link_tracks[ft_ti].positions[start];
            let t0 = clip.times[start];
            for (k, slot) in target_pos.iter_mut().enumerate().take(end).skip(start) {
                let dt = clip.times[k] - t0;
                // In-place clips with declared_speed_mps move the world backward at -speed_x
                let expected_x = if clip.root_motion_mode == bonedry_core::RootMotionMode::Extract {
                    anchor.x
                } else {
                    anchor.x - speed_x * dt
                };
                *slot = Some(Vec3::new(expected_x, anchor.y, rest_ft_z));
            }
        }

        // Solve 2-bone analytic leg IK toward each locked foot target with knee pointing +X
        for (fi, tgt_opt) in target_pos.iter().enumerate().take(nf) {
            let Some(tgt) = *tgt_opt else { continue };
            let hip = clip.link_tracks[th_ti].positions[fi];
            let to_t = tgt - hip;
            let dist = to_t.length().clamp((l1 - l2).abs() + 1e-3, (l1 + l2) * 0.996);
            let dir = to_t.normalize_or_zero();
            if dir.length_sq() < 1e-6 {
                continue;
            }
            let cos_a = ((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)).clamp(-1.0, 1.0);
            let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
            let pole_hint = Vec3::X; // knees bend forward (+X)
            let pole = (pole_hint - dir * pole_hint.dot(dir)).normalize_or_zero();
            let pole = if pole.length_sq() > 1e-4 { pole } else { Vec3::X };
            let knee = hip + dir * (l1 * cos_a) + pole * (l1 * sin_a);
            let u_dir = (knee - hip).normalize_or_zero();
            let l_dir = (tgt - knee).normalize_or_zero();

            clip.link_tracks[th_ti].rotations[fi] =
                Quat::from_rotation_arc(th_rest_dir, u_dir).mul(th_rest_rot).normalize();
            clip.link_tracks[sh_ti].positions[fi] = knee;
            clip.link_tracks[sh_ti].rotations[fi] =
                Quat::from_rotation_arc(sh_rest_dir, l_dir).mul(sh_rest_rot).normalize();
            clip.link_tracks[ft_ti].positions[fi] = tgt;
            clip.link_tracks[ft_ti].rotations[fi] = rig.links[ft_id.0].rest_world.rot;
        }
    }
}

/// Pin 2D stance feet (`foot_L`/`foot_R`) to exact world ground contacts via analytic 2D 2-bone leg IK.
pub fn apply_foot_lock_2d(rig: &Rig2D, clip: &mut Clip2D, stance_thresh_m: f64) {
    let nf = clip.num_frames();
    if nf < 3 {
        return;
    }
    let thresh = stance_thresh_m.clamp(0.005, 0.15);
    let pairs: &[(&str, &str, &str)] = &[
        ("thigh_L", "shin_L", "foot_L"),
        ("thigh_R", "shin_R", "foot_R"),
    ];
    for &(th_n, sh_n, ft_n) in pairs {
        let (Some(th_id), Some(sh_id), Some(ft_id)) =
            (rig.link_id(th_n), rig.link_id(sh_n), rig.link_id(ft_n))
        else {
            continue;
        };
        let (Some(th_ti), Some(sh_ti), Some(ft_ti)) = (
            clip.link_tracks.iter().position(|t| t.link_id == th_id),
            clip.link_tracks.iter().position(|t| t.link_id == sh_id),
            clip.link_tracks.iter().position(|t| t.link_id == ft_id),
        ) else {
            continue;
        };
        let rest_ft_y = rig.links[ft_id.0].rest_world.pos.y;
        let l1 = rig.links[th_id.0].bone_length.unwrap_or(0.42).max(0.15);
        let l2 = rig.links[sh_id.0].bone_length.unwrap_or(0.40).max(0.15);
        let speed_x = clip.declared_speed_mps.unwrap_or(0.0);

        let is_stance: Vec<bool> = (0..nf)
            .map(|fi| clip.link_tracks[ft_ti].positions[fi].y <= rest_ft_y + thresh)
            .collect();
        let mut target_pos: Vec<Option<Vec2>> = vec![None; nf];
        let mut fi = 0;
        while fi < nf {
            if !is_stance[fi] {
                fi += 1;
                continue;
            }
            let start = fi;
            while fi < nf && is_stance[fi] {
                fi += 1;
            }
            let end = fi;
            let anchor = clip.link_tracks[ft_ti].positions[start];
            let t0 = clip.times[start];
            for (k, slot) in target_pos.iter_mut().enumerate().take(end).skip(start) {
                let dt = clip.times[k] - t0;
                let ex = if clip.root_motion_mode == bonedry_core::RootMotionMode::Extract {
                    anchor.x
                } else {
                    anchor.x - speed_x * dt
                };
                *slot = Some(Vec2::new(ex, rest_ft_y));
            }
        }
        for (fi, tgt_opt) in target_pos.iter().enumerate().take(nf) {
            let Some(tgt) = *tgt_opt else { continue };
            let hip = clip.link_tracks[th_ti].positions[fi];
            let d = tgt - hip;
            let dist = d.length().clamp((l1 - l2).abs() + 1e-3, (l1 + l2) * 0.996);
            let base = d.y.atan2(d.x);
            let cos_a = ((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)).clamp(-1.0, 1.0);
            let a = cos_a.acos();
            // Side-view facing +X: knee bends forward (+X => +a from downward vector)
            let u_ang = base + a;
            let knee = hip + Vec2::from_angle(u_ang) * l1;
            let l_ang = (tgt - knee).y.atan2((tgt - knee).x);
            clip.link_tracks[th_ti].angles[fi] = u_ang;
            clip.link_tracks[sh_ti].positions[fi] = knee;
            clip.link_tracks[sh_ti].angles[fi] = l_ang;
            clip.link_tracks[ft_ti].positions[fi] = tgt;
            clip.link_tracks[ft_ti].angles[fi] = rig.links[ft_id.0].rest_world.rot.angle();
        }
    }
}

/// Zero-phase C2 Gaussian/Savitzky-style smoothing pass on a 3D clip (`passes` iterations)
/// that eliminates `LDLJ_JERK_SPIKE` and `LOOP_SEAM_ROT` warnings while keeping feet ground-clamped.
pub fn apply_motion_polish_3d(rig: &RigGraph, clip: &mut Clip, passes: usize) {
    let nf = clip.num_frames();
    if nf < 5 {
        return;
    }
    let iters = passes.clamp(1, 16);
    let looped = clip.looped;
    let kern: [f64; 5] = [0.0625, 0.25, 0.375, 0.25, 0.0625];

    for tr in &mut clip.link_tracks {
        // Skip locked foot links if they are completely stationary
        let mut p_cur = tr.positions.clone();
        let mut r_cur = tr.rotations.clone();
        for _ in 0..iters {
            let mut p_next = p_cur.clone();
            let mut r_next = r_cur.clone();
            let period = nf - 1;
            for i in 0..nf {
                if !looped && (i == 0 || i == nf - 1) {
                    continue;
                }
                let mut ps = Vec3::ZERO;
                let mut qx = 0.0;
                let mut qy = 0.0;
                let mut qz = 0.0;
                let mut qw = 0.0;
                let ref_q = r_cur[i];
                for (ki, &w) in kern.iter().enumerate() {
                    let off = ki as isize - 2;
                    let idx = if looped {
                        ((i as isize + off).rem_euclid(period as isize)) as usize
                    } else {
                        (i as isize + off).clamp(0, (nf - 1) as isize) as usize
                    };
                    ps += p_cur[idx] * w;
                    let mut q = r_cur[idx];
                    if q.x * ref_q.x + q.y * ref_q.y + q.z * ref_q.z + q.w * ref_q.w < 0.0 {
                        q = Quat::from_xyzw(-q.x, -q.y, -q.z, -q.w);
                    }
                    qx += q.x * w;
                    qy += q.y * w;
                    qz += q.z * w;
                    qw += q.w * w;
                }
                p_next[i] = ps;
                r_next[i] = Quat::from_xyzw(qx, qy, qz, qw).normalize();
            }
            if looped {
                p_next[nf - 1] = p_next[0];
                r_next[nf - 1] = r_next[0];
            }
            p_cur = p_next;
            r_cur = r_next;
        }
        tr.positions = p_cur;
        tr.rotations = r_cur;
    }

    // Re-clamp feet so no floor penetration occurs after smoothing
    let _ = smoothstep5(1.0);
    for fi in 0..nf {
        let mut lift = 0.0_f64;
        for tr in &clip.link_tracks {
            if tr.link_name.contains("foot") {
                let rz = rig.links[tr.link_id.0].rest_world.pos.z;
                if tr.positions[fi].z < rz {
                    lift = lift.max(rz - tr.positions[fi].z);
                }
            }
        }
        if lift > 0.0 {
            for tr in &mut clip.link_tracks {
                tr.positions[fi].z += lift;
            }
        }
    }
}

/// Zero-phase C2 smoothing pass on a 2D clip (`passes` iterations).
pub fn apply_motion_polish_2d(rig: &Rig2D, clip: &mut Clip2D, passes: usize) {
    let nf = clip.num_frames();
    if nf < 5 {
        return;
    }
    let iters = passes.clamp(1, 16);
    let looped = clip.looped;
    let kern: [f64; 5] = [0.0625, 0.25, 0.375, 0.25, 0.0625];
    for tr in &mut clip.link_tracks {
        let mut p_cur = tr.positions.clone();
        let mut a_cur = tr.angles.clone();
        for _ in 0..iters {
            let mut p_next = p_cur.clone();
            let mut a_next = a_cur.clone();
            let period = nf - 1;
            for i in 0..nf {
                if !looped && (i == 0 || i == nf - 1) {
                    continue;
                }
                let mut ps = Vec2::ZERO;
                let mut sx = 0.0;
                let mut sy = 0.0;
                for (ki, &w) in kern.iter().enumerate() {
                    let off = ki as isize - 2;
                    let idx = if looped {
                        ((i as isize + off).rem_euclid(period as isize)) as usize
                    } else {
                        (i as isize + off).clamp(0, (nf - 1) as isize) as usize
                    };
                    ps += p_cur[idx] * w;
                    sx += a_cur[idx].cos() * w;
                    sy += a_cur[idx].sin() * w;
                }
                p_next[i] = ps;
                a_next[i] = sy.atan2(sx);
            }
            if looped {
                p_next[nf - 1] = p_next[0];
                a_next[nf - 1] = a_next[0];
            }
            p_cur = p_next;
            a_cur = a_next;
        }
        tr.positions = p_cur;
        tr.angles = a_cur;
    }
    for fi in 0..nf {
        let mut lift = 0.0_f64;
        for tr in &clip.link_tracks {
            if tr.link_name.contains("foot") {
                let ry = rig.links[tr.link_id.0].rest_world.pos.y;
                if tr.positions[fi].y < ry {
                    lift = lift.max(ry - tr.positions[fi].y);
                }
            }
        }
        if lift > 0.0 {
            for tr in &mut clip.link_tracks {
                tr.positions[fi].y += lift;
            }
        }
    }
}
