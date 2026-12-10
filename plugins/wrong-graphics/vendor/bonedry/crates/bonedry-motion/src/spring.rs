use bonedry_core::{Quat, Vec3};

const LN2_X2: f64 = 2.0 * std::f64::consts::LN_2;

/// Compute Holden (2021) critically damped spring decay rate `y` from `halflife` (seconds).
#[inline]
pub fn halflife_to_damping(halflife: f64) -> f64 {
    LN2_X2 / (halflife.max(0.0) + 1e-5)
}

/// Exact closed-form critically damped spring decay toward 0 on R (unconditionally stable for any `dt`).
#[inline]
pub fn spring_decay_f64(x: f64, v: f64, halflife: f64, dt: f64) -> (f64, f64) {
    if dt <= 0.0 {
        return (x, v);
    }
    let y = halflife_to_damping(halflife);
    let j1 = v + y * x;
    let e = (-y * dt).exp();
    let x_next = e * (x + j1 * dt);
    let v_next = e * (v - j1 * y * dt);
    (x_next, v_next)
}

/// Exact closed-form critically damped spring decay toward `Vec3::ZERO` on R^3.
#[inline]
pub fn spring_decay_vec3(x: Vec3, v: Vec3, halflife: f64, dt: f64) -> (Vec3, Vec3) {
    if dt <= 0.0 {
        return (x, v);
    }
    let y = halflife_to_damping(halflife);
    let j1 = v + x * y;
    let e = (-y * dt).exp();
    let x_next = (x + j1 * dt) * e;
    let v_next = (v - j1 * (y * dt)) * e;
    (x_next, v_next)
}

/// Exact critically damped spring following `target` on R^3.
#[inline]
pub fn spring_follow_vec3(
    curr: Vec3,
    vel: Vec3,
    target: Vec3,
    halflife: f64,
    dt: f64,
) -> (Vec3, Vec3) {
    let (off_next, v_next) = spring_decay_vec3(curr - target, vel, halflife, dt);
    (target + off_next, v_next)
}

/// Exact closed-form critically damped spring decay toward identity on SO(3)
/// via `quat_log` -> R^3 exact decay -> `quat_exp`.
#[inline]
pub fn spring_decay_quat(q_off: Quat, omega: Vec3, halflife: f64, dt: f64) -> (Quat, Vec3) {
    let x = q_off.normalize().log_so3();
    let (x_next, w_next) = spring_decay_vec3(x, omega, halflife, dt);
    (Quat::exp_so3(x_next), w_next)
}

/// Exact critically damped spring following `q_target` on SO(3).
#[inline]
pub fn spring_follow_quat(
    q_curr: Quat,
    omega: Vec3,
    q_target: Quat,
    halflife: f64,
    dt: f64,
) -> (Quat, Vec3) {
    // Shortest-arc rotational offset q_off = q_curr * q_target^-1
    let mut q_off = q_curr.mul(q_target.conjugate()).normalize();
    if q_off.w < 0.0 {
        q_off = q_off.neg_sign();
    }
    let (q_off_next, w_next) = spring_decay_quat(q_off, omega, halflife, dt);
    let q_shown = q_off_next.mul(q_target).normalize().align_hemisphere(q_curr);
    (q_shown, w_next)
}
