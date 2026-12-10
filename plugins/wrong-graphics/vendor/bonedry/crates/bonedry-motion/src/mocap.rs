//! Automated motion-capture cleanup (`clean_mocap`):
//! 1. Quaternion hemisphere unwrapping (eliminates `QUAT_FLIP`),
//! 2. Zero-phase C² binomial/Savitzky-style denoising (suppresses sensor jitter & `LDLJ_JERK_SPIKE`),
//! 3. Ground-contact floor clamping (`ground_z`),
//! 4. Analytic 2-bone leg IK foot-locking (`FOOT_SLIDE` -> `0.00 m/s`),
//! 5. Optional quintic loop-closure blending (`LOOP_CLOSURE`).

use crate::polish::{apply_foot_lock_3d, apply_motion_polish_3d};
use bonedry_core::{Clip, Quat, RigGraph};

/// Configuration for [`clean_mocap_3d`].
#[derive(Debug, Clone, Copy)]
pub struct CleanMocapConfig {
    /// Number of zero-phase C² denoising passes (`0` disables smoothing).
    pub denoise_passes: usize,
    /// Pin stance feet to exact ground contacts via 2-bone analytic leg IK.
    pub lock_feet: bool,
    /// Foot stance height threshold above rest foot Z in meters.
    pub foot_thresh_m: f64,
    /// Optional ground floor plane Z in meters (lifts frames where feet penetrate below `ground_z`).
    pub ground_z: Option<f64>,
    /// Smoothly blend the tail frames into frame 0 so the cleaned clip loops seamlessly.
    pub make_loop: bool,
}

impl Default for CleanMocapConfig {
    fn default() -> Self {
        Self {
            denoise_passes: 2,
            lock_feet: true,
            foot_thresh_m: 0.055,
            ground_z: Some(0.0),
            make_loop: false,
        }
    }
}

#[inline]
fn quintic(u: f64) -> f64 {
    let x = u.clamp(0.0, 1.0);
    x * x * x * (x * (x * 6.0 - 15.0) + 10.0)
}

/// Clean raw motion-capture data on a 3D [`Clip`] in place.
pub fn clean_mocap_3d(rig: &RigGraph, clip: &mut Clip, cfg: CleanMocapConfig) {
    let nf = clip.num_frames();
    if nf < 2 {
        return;
    }

    // 1. Quaternion hemisphere unwrapping on every link track (guarantees 0 QUAT_FLIP)
    for tr in &mut clip.link_tracks {
        for fi in 1..tr.rotations.len() {
            let prev = tr.rotations[fi - 1];
            let cur = tr.rotations[fi];
            if prev.x * cur.x + prev.y * cur.y + prev.z * cur.z + prev.w * cur.w < 0.0 {
                tr.rotations[fi] = Quat::from_xyzw(-cur.x, -cur.y, -cur.z, -cur.w);
            }
        }
    }

    // 2. Zero-phase C² denoising (suppresses sensor noise & LDLJ jerk spikes)
    if cfg.denoise_passes > 0 {
        apply_motion_polish_3d(rig, clip, cfg.denoise_passes);
    }

    // 3. Floor contact lift (prevents foot penetration below ground_z)
    if let Some(gz) = cfg.ground_z {
        for fi in 0..nf {
            let mut min_foot_z = f64::INFINITY;
            for tr in &clip.link_tracks {
                if tr.link_name.contains("foot") || tr.link_name.contains("toe") {
                    if let Some(&p) = tr.positions.get(fi) {
                        min_foot_z = min_foot_z.min(p.z);
                    }
                }
            }
            if min_foot_z.is_finite() && min_foot_z < gz {
                let lift = gz - min_foot_z;
                for tr in &mut clip.link_tracks {
                    if let Some(p) = tr.positions.get_mut(fi) {
                        p.z += lift;
                    }
                }
            }
        }
    }

    // 4. Analytic 2-bone leg IK foot locking (eliminates FOOT_SLIDE on stance intervals)
    if cfg.lock_feet {
        apply_foot_lock_3d(rig, clip, cfg.foot_thresh_m);
    }

    // 5. Optional loop-closure quintic wrap AFTER foot-locking so frame 0 == frame N-1 exactly
    if cfg.make_loop && nf >= 6 {
        clip.looped = true;
        let blend_len = (nf / 5).clamp(3, 12).min(nf - 1);
        for tr in &mut clip.link_tracks {
            if tr.positions.len() < nf || tr.rotations.len() < nf {
                continue;
            }
            let p0 = tr.positions[0];
            let r0 = tr.rotations[0];
            let p_end = tr.positions[nf - 1];
            let r_end = tr.rotations[nf - 1];
            let dp = p0 - p_end;
            for k in 0..=blend_len {
                let fi = nf - 1 - blend_len + k;
                let w = quintic(k as f64 / blend_len as f64);
                tr.positions[fi] += dp * w;
                let mut target_r = r0;
                if target_r.x * r_end.x
                    + target_r.y * r_end.y
                    + target_r.z * r_end.z
                    + target_r.w * r_end.w
                    < 0.0
                {
                    target_r = Quat::from_xyzw(-target_r.x, -target_r.y, -target_r.z, -target_r.w);
                }
                tr.rotations[fi] = tr.rotations[fi].slerp(target_r, w).normalize();
            }
            tr.positions[nf - 1] = p0;
            tr.rotations[nf - 1] = r0;
        }
        // Periodic C2 passes eliminate any remaining loop-seam velocity/rotation jump cleanly
        if cfg.denoise_passes > 0 {
            apply_motion_polish_3d(rig, clip, cfg.denoise_passes.max(2));
        }
    }

    // 6. Final hemisphere pass to keep post-IK quaternions strictly continuous
    for tr in &mut clip.link_tracks {
        for fi in 1..tr.rotations.len() {
            let prev = tr.rotations[fi - 1];
            let cur = tr.rotations[fi];
            if prev.x * cur.x + prev.y * cur.y + prev.z * cur.z + prev.w * cur.w < 0.0 {
                tr.rotations[fi] = Quat::from_xyzw(-cur.x, -cur.y, -cur.z, -cur.w);
            }
        }
    }
}
