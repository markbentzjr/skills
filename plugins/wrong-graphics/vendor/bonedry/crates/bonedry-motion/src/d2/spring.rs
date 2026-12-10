use crate::spring::spring_decay_f64;
use bonedry_core::{Clip2D, Vec2};

/// Exact closed-form Holden critically-damped spring decay on `R^2`.
#[inline]
#[must_use]
pub fn spring_decay_vec2(x: Vec2, v: Vec2, halflife: f64, dt: f64) -> (Vec2, Vec2) {
    let (nx, vx) = spring_decay_f64(x.x, v.x, halflife, dt);
    let (ny, vy) = spring_decay_f64(x.y, v.y, halflife, dt);
    (Vec2::new(nx, ny), Vec2::new(vx, vy))
}

/// Critically-damped spring tracking target `target` in `R^2`.
#[inline]
#[must_use]
pub fn spring_follow_vec2(
    x: Vec2,
    v: Vec2,
    target: Vec2,
    halflife: f64,
    dt: f64,
) -> (Vec2, Vec2) {
    let (off, nv) = spring_decay_vec2(x - target, v, halflife, dt);
    (target + off, nv)
}

/// Critically-damped spring tracking an unwrapped scalar angle (radians).
#[inline]
#[must_use]
pub fn spring_follow_angle(a: f64, w: f64, target: f64, halflife: f64, dt: f64) -> (f64, f64) {
    let (off, nw) = spring_decay_f64(a - target, w, halflife, dt);
    (target + off, nw)
}

/// Apply Holden exact critically-damped spring smoothing across all link tracks of a [`Clip2D`].
/// If `clip.looped` is true, pre-warms for one full cycle so start and end seams stay continuous.
pub fn smooth_clip_spring_2d(clip: &mut Clip2D, halflife: f64) {
    let n = clip.num_frames();
    if n < 3 || halflife <= 1e-6 {
        return;
    }
    let dt = clip.duration / ((n - 1) as f64);

    for tr in &mut clip.link_tracks {
        let orig_p = tr.positions.clone();
        let orig_a = tr.angles.clone();

        let mut p = orig_p[0];
        let mut vp = Vec2::ZERO;
        let mut a = orig_a[0];
        let mut va = 0.0;

        if clip.looped {
            // Warm up for 2 periods so periodic steady-state matches frame 0 and frame N-1
            let delta_a = orig_a[n - 1] - orig_a[0];
            for pass in 0..2 {
                let offset_a = delta_a * (pass as f64 - 2.0);
                for i in 0..(n - 1) {
                    let (np, nvp) = spring_follow_vec2(p, vp, orig_p[i], halflife, dt);
                    let (na, nva) = spring_follow_angle(a, va, orig_a[i] + offset_a, halflife, dt);
                    p = np;
                    vp = nvp;
                    a = na;
                    va = nva;
                }
            }
        }

        for i in 0..n {
            if i > 0 || clip.looped {
                let (np, nvp) = spring_follow_vec2(p, vp, orig_p[i], halflife, dt);
                let (na, nva) = spring_follow_angle(a, va, orig_a[i], halflife, dt);
                p = np;
                vp = nvp;
                a = na;
                va = nva;
            }
            tr.positions[i] = p;
            tr.angles[i] = a;
        }

        if clip.looped {
            // Enforce exact loop closure on endpoint without introducing velocity jump
            let end_err_p = tr.positions[0] - tr.positions[n - 1];
            let target_turn = orig_a[n - 1] - orig_a[0];
            let end_err_a = (tr.angles[0] + target_turn) - tr.angles[n - 1];
            for i in 0..n {
                let u = (i as f64) / ((n - 1) as f64);
                let w = u * u * (3.0 - 2.0 * u);
                tr.positions[i] += end_err_p * w;
                tr.angles[i] += end_err_a * w;
            }
        }
    }
}
