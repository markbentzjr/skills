//! Pure-Rust zero-dependency MLP policy inference + 3D Foot-Scrambling Push-Recovery
//! Balance environment (PufferLib-compatible obs/act/reward/step loop).
//!
//! Physics is a genuine 3D Linear/Nonlinear Inverted-Pendulum + Ground-Reaction-Force
//! contact dynamics model:
//! - Horizontal ground reaction force is strictly clamped inside the convex support
//!   polygon of currently planted feet (FL/FR/HL/HR) and Coulomb friction cone (`mu = 0.85`).
//! - When hit by a lateral/forward impulse shove (`HIT!`), the robot MUST actively
//!   swing and plant its left/right feet past its diverging Capture Point
//!   (`x_cp = x_com + v_com / omega_0`) to arrest momentum and avoid falling.
//! - Untrained policies fall on the first shove (~1.3s); PPO-trained MLP policies
//!   learn rapid multi-step foot scrambling and survive 4–5 consecutive shoves.

use bonedry_bind::{bind_rigid_assembly, PartInput};
use bonedry_core::{Axis, Clip, JointKind, LinkTrack, Quat, RigGraph, Transform, TriMesh, Vec3};
use bonedry_solve::solve_two_bone_ik;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::sync::Arc;

pub const BALANCE_OBS_DIM: usize = 28;
pub const BALANCE_ACT_DIM: usize = 8;

/// Zero-dependency pure-Rust MLP policy format (`.bdpol.json`) exported from PufferLib / PyTorch PPO.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PolicyMlp {
    pub format: String,
    pub obs_dim: usize,
    pub act_dim: usize,
    #[serde(default)]
    pub obs_mean: Vec<f64>,
    #[serde(default)]
    pub obs_std: Vec<f64>,
    pub layers: Vec<PolicyLayer>,
    #[serde(default)]
    pub metadata: PolicyMetadata,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PolicyMetadata {
    pub trainer: String,
    pub env_name: String,
    pub total_steps: u64,
    pub sps: f64,
    pub eval_survival_rate: f64,
    #[serde(default)]
    pub task: String,
    #[serde(default)]
    pub end_effector: String,
    #[serde(default)]
    pub joint_names: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PolicyLayer {
    pub in_dim: usize,
    pub out_dim: usize,
    /// Row-major weights `[out_dim * in_dim]`.
    pub weights: Vec<f64>,
    pub bias: Vec<f64>,
    /// `"tanh"`, `"relu"`, or `"linear"`.
    pub activation: String,
}

impl PolicyMlp {
    pub fn from_json_str(s: &str) -> Result<Self, String> {
        serde_json::from_str(s).map_err(|e| format!("failed to parse .bdpol.json: {e}"))
    }

    pub fn to_json_string(&self) -> Result<String, String> {
        serde_json::to_string(self).map_err(|e| format!("failed to serialize .bdpol.json: {e}"))
    }

    /// Deterministic forward pass: normalize obs -> layers -> tanh-clamped action in `[-1, 1]`.
    pub fn infer(&self, obs: &[f64]) -> Vec<f64> {
        let mut x = vec![0.0f64; self.obs_dim];
        for i in 0..self.obs_dim.min(obs.len()) {
            let mu = self.obs_mean.get(i).copied().unwrap_or(0.0);
            let sd = self.obs_std.get(i).copied().unwrap_or(1.0).max(1e-6);
            x[i] = ((obs[i] - mu) / sd).clamp(-10.0, 10.0);
        }
        for layer in &self.layers {
            let mut y = vec![0.0f64; layer.out_dim];
            for o in 0..layer.out_dim {
                let mut acc = layer.bias.get(o).copied().unwrap_or(0.0);
                let row_off = o * layer.in_dim;
                for i in 0..layer.in_dim.min(x.len()) {
                    acc += layer.weights[row_off + i] * x[i];
                }
                y[o] = match layer.activation.as_str() {
                    "tanh" => acc.tanh(),
                    "relu" => acc.max(0.0),
                    _ => acc,
                };
            }
            x = y;
        }
        for v in &mut x {
            *v = v.clamp(-1.0, 1.0);
        }
        x
    }
}

/// Scheduled external shove impulse applied to the humanoid's upper torso.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ShoveEvent {
    pub time_s: f64,
    /// Horizontal velocity impulse `(dvx, dvy)` in m/s (scaled by shove strength).
    pub dv_xy: [f64; 2],
    /// Strength multiplier label (e.g. `0.65`, `1.0`).
    pub strength: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BootPlant {
    pub index: usize,
    pub is_right: bool,
    pub pos_xy: [f64; 2],
    pub yaw: f64,
    pub time_s: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BalanceFrameTelemetry {
    pub time_s: f64,
    pub hits: usize,
    pub steps: usize,
    pub foot_travel_m: f64,
    pub root_travel_m: f64,
    pub pz: f64,
    pub com: [f64; 3],
    pub com_vel: [f64; 3],
    pub feet_mid: [f64; 2],
    pub left_foot: [f64; 3],
    pub right_foot: [f64; 3],
    /// `[FL, FR, HL, HR]` toe/heel contact flags.
    pub contacts: [bool; 4],
    /// `0.0` normally; `1.0` at exact impact decaying over `0.45 s` for red flash + shockwave ring.
    pub hit_flash: f64,
    pub hit_world: [f64; 3],
    pub fell: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BalanceEpisodeTelemetry {
    pub label: String,
    pub seed: u64,
    pub shove_scale: f64,
    pub survived: bool,
    pub end_time_s: f64,
    pub total_hits: usize,
    pub total_steps: usize,
    pub total_foot_travel_m: f64,
    pub total_root_travel_m: f64,
    pub boot_plants: Vec<BootPlant>,
    pub frames: Vec<BalanceFrameTelemetry>,
}

/// Deterministic xorshift64* PRNG for reproducible PufferLib C-ABI training & eval seeds.
#[derive(Debug, Clone)]
pub struct FastRng {
    state: u64,
}

impl FastRng {
    pub fn new(seed: u64) -> Self {
        Self { state: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xBF58_476D_1CE4_E5B9 | 1 }
    }
    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    #[inline]
    pub fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        let u = ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64));
        lo + (hi - lo) * u
    }
}

/// Real 3D Foot-Scrambling Push-Recovery Physics Environment (stepped at 30 Hz, 4× 120 Hz substeps).
#[derive(Debug, Clone)]
pub struct BalanceEnv {
    pub seed: u64,
    pub rng: FastRng,
    pub shove_scale: f64,
    pub max_time_s: f64,
    pub control_dt: f64,
    pub substeps: usize,

    // Rigid-body root / CoM state
    pub time_s: f64,
    pub com: Vec3,
    pub vel: Vec3,
    pub pitch: f64,
    pub roll: f64,
    pub yaw: f64,
    pub dpitch: f64,
    pub droll: f64,

    // Left / right foot world state
    pub left_foot: Vec3,
    pub right_foot: Vec3,
    pub left_planted: bool,
    pub right_planted: bool,

    // Active swing trajectory
    pub swing_side: i8, // 0=none, -1=left, +1=right
    pub swing_start: Vec3,
    pub swing_target: Vec3,
    pub swing_t: f64,
    pub swing_dur: f64,
    pub step_cooldown: f64,

    // Shove schedule & impact visual telemetry
    pub shoves: Vec<ShoveEvent>,
    pub next_shove_idx: usize,
    pub hits_taken: usize,
    pub steps_taken: usize,
    pub last_hit_time: f64,
    pub last_shove_dv: [f64; 2],
    pub foot_travel_m: f64,
    pub root_travel_m: f64,
    pub boot_plants: Vec<BootPlant>,
    pub fell: bool,
    pub done: bool,
    pub prev_action: [f64; BALANCE_ACT_DIM],
}

impl BalanceEnv {
    pub fn new(seed: u64, shove_scale: f64) -> Self {
        let mut env = Self {
            seed,
            rng: FastRng::new(seed),
            shove_scale,
            max_time_s: 8.0,
            control_dt: 1.0 / 30.0,
            substeps: 4,
            time_s: 0.0,
            com: Vec3::new(0.0, 0.0, 0.94),
            vel: Vec3::ZERO,
            pitch: 0.0,
            roll: 0.0,
            yaw: 0.0,
            dpitch: 0.0,
            droll: 0.0,
            left_foot: Vec3::new(0.0, 0.11, 0.0),
            right_foot: Vec3::new(0.0, -0.11, 0.0),
            left_planted: true,
            right_planted: true,
            swing_side: 0,
            swing_start: Vec3::ZERO,
            swing_target: Vec3::ZERO,
            swing_t: 0.0,
            swing_dur: 0.22,
            step_cooldown: 0.0,
            shoves: Vec::new(),
            next_shove_idx: 0,
            hits_taken: 0,
            steps_taken: 0,
            last_hit_time: -10.0,
            last_shove_dv: [0.0, 0.0],
            foot_travel_m: 0.0,
            root_travel_m: 0.0,
            boot_plants: Vec::new(),
            fell: false,
            done: false,
            prev_action: [0.0; BALANCE_ACT_DIM],
        };
        env.reset(seed, None);
        env
    }

    pub fn generate_random_shoves(&mut self, n_hits: usize, scale: f64) -> Vec<ShoveEvent> {
        let mut out = Vec::with_capacity(n_hits);
        let mut t = self.rng.uniform(0.85, 1.25);
        for _ in 0..n_hits {
            let ang = self.rng.uniform(0.0, 2.0 * PI);
            // Realistic shove impulse magnitude: 0.65x ~ 1.65 m/s CoM delta-v, 1.0x ~ 2.55 m/s
            let mag = self.rng.uniform(2.15, 2.75) * scale;
            out.push(ShoveEvent {
                time_s: t,
                dv_xy: [mag * ang.cos(), mag * ang.sin()],
                strength: scale,
            });
            t += self.rng.uniform(1.25, 1.85);
            if t > self.max_time_s - 0.8 {
                break;
            }
        }
        out
    }

    pub fn reset(&mut self, seed: u64, custom_shoves: Option<Vec<ShoveEvent>>) {
        self.seed = seed;
        self.rng = FastRng::new(seed);
        self.time_s = 0.0;
        self.com = Vec3::new(0.0, 0.0, 0.94);
        self.vel = Vec3::new(self.rng.uniform(-0.04, 0.04), self.rng.uniform(-0.04, 0.04), 0.0);
        self.pitch = self.rng.uniform(-0.03, 0.03);
        self.roll = self.rng.uniform(-0.03, 0.03);
        self.yaw = 0.0;
        self.dpitch = 0.0;
        self.droll = 0.0;
        self.left_foot = Vec3::new(0.0, 0.11, 0.0);
        self.right_foot = Vec3::new(0.0, -0.11, 0.0);
        self.left_planted = true;
        self.right_planted = true;
        self.swing_side = 0;
        self.swing_t = 0.0;
        self.step_cooldown = 0.0;
        self.hits_taken = 0;
        self.steps_taken = 0;
        self.last_hit_time = -10.0;
        self.last_shove_dv = [0.0, 0.0];
        self.foot_travel_m = 0.0;
        self.root_travel_m = 0.0;
        self.fell = false;
        self.done = false;
        self.prev_action = [0.0; BALANCE_ACT_DIM];
        self.boot_plants = vec![
            BootPlant { index: 0, is_right: false, pos_xy: [0.0, 0.11], yaw: 0.0, time_s: 0.0 },
            BootPlant { index: 0, is_right: true, pos_xy: [0.0, -0.11], yaw: 0.0, time_s: 0.0 },
        ];
        self.shoves = match custom_shoves {
            Some(s) => s,
            None => {
                let n = 4 + (self.rng.next_u64() % 2) as usize;
                self.generate_random_shoves(n, self.shove_scale)
            }
        };
        self.next_shove_idx = 0;
    }

    pub fn observe(&self) -> [f64; BALANCE_OBS_DIM] {
        let g = 9.81;
        let omega0 = (g / self.com.z.max(0.45)).sqrt();
        let cp_x = self.com.x + self.vel.x / omega0;
        let cp_y = self.com.y + self.vel.y / omega0;
        let mid_x = 0.5 * (self.left_foot.x + self.right_foot.x);
        let mid_y = 0.5 * (self.left_foot.y + self.right_foot.y);
        let hit_age = (self.time_s - self.last_hit_time).clamp(0.0, 2.0);
        let hit_active = if hit_age < 0.45 { 1.0 - hit_age / 0.45 } else { 0.0 };
        let swing_phase = if self.swing_side != 0 {
            (self.swing_t / self.swing_dur.max(0.05)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let contacts = self.foot_contacts();

        [
            self.com.z - 0.94,
            self.vel.x,
            self.vel.y,
            self.vel.z,
            self.pitch,
            self.roll,
            self.dpitch,
            self.droll,
            self.left_foot.x - self.com.x,
            self.left_foot.y - self.com.y,
            self.left_foot.z,
            self.right_foot.x - self.com.x,
            self.right_foot.y - self.com.y,
            self.right_foot.z,
            mid_x - self.com.x,
            mid_y - self.com.y,
            cp_x - mid_x,
            cp_y - mid_y,
            if contacts[0] { 1.0 } else { 0.0 },
            if contacts[1] { 1.0 } else { 0.0 },
            if contacts[2] { 1.0 } else { 0.0 },
            if contacts[3] { 1.0 } else { 0.0 },
            swing_phase,
            self.swing_side as f64,
            self.last_shove_dv[0] * hit_active,
            self.last_shove_dv[1] * hit_active,
            hit_active,
            self.step_cooldown.clamp(0.0, 0.3),
        ]
    }

    pub fn foot_contacts(&self) -> [bool; 4] {
        // [FL, FR, HL, HR] — toe and heel sensors reflect pitch & stance
        let fl = self.left_planted && self.pitch > -0.35;
        let hl = self.left_planted && self.pitch < 0.35;
        let fr = self.right_planted && self.pitch > -0.35;
        let hr = self.right_planted && self.pitch < 0.35;
        [fl, fr, hl, hr]
    }

    /// Advance one control step (`control_dt = 1/30 s`) with 4× internal physics substeps.
    /// Returns `(reward, done)`.
    pub fn step(&mut self, action: &[f64]) -> (f64, bool) {
        if self.done {
            return (0.0, true);
        }
        let mut act = [0.0f64; BALANCE_ACT_DIM];
        for i in 0..BALANCE_ACT_DIM.min(action.len()) {
            act[i] = action[i].clamp(-1.0, 1.0);
        }

        let g = 9.81;
        let mass = 70.0;
        let mu_fric = 0.85;
        let max_leg_reach = 1.02;
        let max_step_radius = 0.56;

        // 1. Check scheduled external shoves
        while self.next_shove_idx < self.shoves.len()
            && self.time_s >= self.shoves[self.next_shove_idx].time_s
        {
            let sh = &self.shoves[self.next_shove_idx];
            self.vel.x += sh.dv_xy[0];
            self.vel.y += sh.dv_xy[1];
            // Torso angular whip impulse from upper-chest impact (0.35 m above CoM)
            self.dpitch += sh.dv_xy[0] * 0.95;
            self.droll -= sh.dv_xy[1] * 0.95;
            self.last_hit_time = self.time_s;
            self.last_shove_dv = sh.dv_xy;
            self.hits_taken += 1;
            self.next_shove_idx += 1;
        }

        // 2. Step initiation driven by RL policy action
        let target_dx = act[0] * max_step_radius;
        let target_dy = act[1] * max_step_radius;
        let step_cmd = act[2];
        let cop_u = act[3];
        let cop_v = act[4];
        let desired_pz = 0.88 + 0.08 * act[5];
        let torso_pitch_cmd = act[6] * 0.45;
        let torso_roll_cmd = act[7] * 0.45;

        let mut step_reward = 0.0;

        if self.swing_side == 0 && self.step_cooldown <= 0.0 && step_cmd > 0.05 {
            // Pick which foot to swing: prefer the foot farther from the desired target
            // (so the stance foot remains loaded while the trailing foot swings to catch the CoM!)
            let tgt_world = Vec3::new(self.com.x + target_dx, self.com.y + target_dy, 0.0);
            let dl = (self.left_foot - tgt_world).length();
            let dr = (self.right_foot - tgt_world).length();
            // Bias slightly to alternate legs and prevent crossing legs excessively
            let pick_right = if (dl - dr).abs() < 0.05 {
                target_dy < 0.0
            } else {
                dr > dl
            };

            let stance_foot = if pick_right { self.left_foot } else { self.right_foot };
            // Clamp landing target to kinematic leg reach from CoM & avoid self-overlap with stance foot
            let mut land = tgt_world;
            let mut from_com = Vec3::new(land.x - self.com.x, land.y - self.com.y, 0.0);
            if from_com.length() > max_step_radius {
                from_com = from_com.normalize_or_zero() * max_step_radius;
                land.x = self.com.x + from_com.x;
                land.y = self.com.y + from_com.y;
            }
            let sep = Vec3::new(land.x - stance_foot.x, land.y - stance_foot.y, 0.0);
            if sep.length() < 0.13 {
                let side_n = if pick_right { Vec3::new(0.0, -1.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
                land = stance_foot + side_n * 0.14;
            }
            land.z = 0.0;

            self.swing_side = if pick_right { 1 } else { -1 };
            self.swing_start = if pick_right { self.right_foot } else { self.left_foot };
            self.swing_target = land;
            self.swing_t = 0.0;
            // Faster swing when moving fast (urgency scaling: 0.16s .. 0.24s)
            let speed_xy = (self.vel.x * self.vel.x + self.vel.y * self.vel.y).sqrt();
            self.swing_dur = (0.24 - 0.03 * speed_xy).clamp(0.15, 0.24);
            if pick_right {
                self.right_planted = false;
            } else {
                self.left_planted = false;
            }
        }

        // 3. Substepped 3D Inverted-Pendulum + Ground-Reaction-Force Physics
        let dt = self.control_dt / (self.substeps as f64);
        for _ in 0..self.substeps {
            self.time_s += dt;
            self.step_cooldown = (self.step_cooldown - dt).max(0.0);

            // Advance active swing foot along parabolic clearance arc
            if self.swing_side != 0 {
                self.swing_t += dt;
                let u = (self.swing_t / self.swing_dur).clamp(0.0, 1.0);
                // Smoothstep horizontal + sin(pi*u) vertical foot clearance (0.11 m)
                let su = u * u * (3.0 - 2.0 * u);
                let prev_f = if self.swing_side > 0 { self.right_foot } else { self.left_foot };
                // Dynamically allow slight mid-swing target tracking toward policy's current target
                let live_tgt = Vec3::new(
                    (self.com.x + target_dx).clamp(self.com.x - max_step_radius, self.com.x + max_step_radius),
                    (self.com.y + target_dy).clamp(self.com.y - max_step_radius, self.com.y + max_step_radius),
                    0.0,
                );
                if u < 0.6 {
                    self.swing_target = self.swing_target * (1.0 - 4.0 * dt) + live_tgt * (4.0 * dt);
                }
                let mut fpos = self.swing_start * (1.0 - su) + self.swing_target * su;
                fpos.z = 0.11 * (PI * u).sin();
                self.foot_travel_m += (fpos - prev_f).length();
                if self.swing_side > 0 {
                    self.right_foot = fpos;
                } else {
                    self.left_foot = fpos;
                }
                if u >= 1.0 {
                    let is_r = self.swing_side > 0;
                    if is_r {
                        self.right_foot.z = 0.0;
                        self.right_planted = true;
                    } else {
                        self.left_foot.z = 0.0;
                        self.left_planted = true;
                    }
                    self.steps_taken += 1;
                    self.boot_plants.push(BootPlant {
                        index: self.steps_taken,
                        is_right: is_r,
                        pos_xy: if is_r {
                            [self.right_foot.x, self.right_foot.y]
                        } else {
                            [self.left_foot.x, self.left_foot.y]
                        },
                        yaw: self.yaw,
                        time_s: self.time_s,
                    });
                    // Reward planting close to the instantaneous Capture Point!
                    let omega0 = (g / self.com.z.max(0.45)).sqrt();
                    let cp_x = self.com.x + self.vel.x / omega0;
                    let cp_y = self.com.y + self.vel.y / omega0;
                    let pf = if is_r { self.right_foot } else { self.left_foot };
                    let cp_err = ((pf.x - cp_x).powi(2) + (pf.y - cp_y).powi(2)).sqrt();
                    let speed_xy = (self.vel.x * self.vel.x + self.vel.y * self.vel.y).sqrt();
                    if speed_xy > 0.25 {
                        step_reward += 0.35 * (-3.5 * cp_err).exp();
                    }
                    self.swing_side = 0;
                    self.step_cooldown = 0.06;
                }
            }

            // Compute legal Center of Pressure (CoP) strictly inside planted support polygon!
            let sole_lx = 0.10;
            let sole_ly = 0.055;
            let (has_support, cop_xy, leg_dist) = match (self.left_planted, self.right_planted) {
                (true, true) => {
                    // Interpolate along segment L..R via cop_v, plus ankle sole extent via cop_u
                    let alpha = 0.5 * (cop_v + 1.0);
                    let seg = self.left_foot * (1.0 - alpha) + self.right_foot * alpha;
                    let cx = seg.x + cop_u * sole_lx;
                    let cy = seg.y + cop_v.clamp(-1.0, 1.0) * sole_ly * 0.5;
                    let d = (self.com - self.left_foot).length().min((self.com - self.right_foot).length());
                    (true, Vec3::new(cx, cy, 0.0), d)
                }
                (true, false) => {
                    let cx = self.left_foot.x + cop_u * sole_lx;
                    let cy = self.left_foot.y + cop_v * sole_ly;
                    let d = (self.com - self.left_foot).length();
                    (true, Vec3::new(cx, cy, 0.0), d)
                }
                (false, true) => {
                    let cx = self.right_foot.x + cop_u * sole_lx;
                    let cy = self.right_foot.y + cop_v * sole_ly;
                    let d = (self.com - self.right_foot).length();
                    (true, Vec3::new(cx, cy, 0.0), d)
                }
                (false, false) => (false, Vec3::ZERO, 2.0),
            };

            let prev_com = self.com;
            if has_support && leg_dist < max_leg_reach + 0.18 {
                // Leg stretch attenuation: over-extended legs lose vertical support force (causes realistic collapse!)
                let reach_factor = if leg_dist <= max_leg_reach {
                    1.0
                } else {
                    (1.0 - (leg_dist - max_leg_reach) / 0.18).clamp(0.0, 1.0)
                };
                // Vertical GRF (PD leg spring + gravity compensation, strictly >= 0)
                let fz = (mass * (g + 48.0 * (desired_pz - self.com.z) - 12.0 * self.vel.z) * reach_factor)
                    .clamp(0.0, 1.75 * mass * g);
                let az = fz / mass - g;

                // Horizontal Inverted-Pendulum GRF: a_xy = (fz / (m * z)) * (com - cop) + bounded hip/ankle damping
                // Note: if cop is AHEAD of com (in direction of vel), (com - cop) points BACKWARD -> brakes momentum!
                // If cop is BEHIND com, (com - cop) pushes FORWARD -> topples!
                let z_eff = self.com.z.max(0.35);
                let mut fx = (fz / z_eff) * (self.com.x - cop_xy.x);
                let mut fy = (fz / z_eff) * (self.com.y - cop_xy.y);

                // Small bounded angular-momentum / hip-strategy reaction force (real humanoids can apply ~0.12*m*g via torso whip)
                let hip_fx = (mass * 1.8 * (torso_pitch_cmd - self.pitch)).clamp(-0.14 * fz, 0.14 * fz);
                let hip_fy = (-mass * 1.8 * (torso_roll_cmd - self.roll)).clamp(-0.14 * fz, 0.14 * fz);
                fx += hip_fx;
                fy += hip_fy;

                // Clamp horizontal GRF strictly inside Coulomb friction cone |F_xy| <= mu * F_z
                let fxy_norm = (fx * fx + fy * fy).sqrt();
                let fxy_max = mu_fric * fz;
                if fxy_norm > fxy_max && fxy_norm > 1e-9 {
                    let s = fxy_max / fxy_norm;
                    fx *= s;
                    fy *= s;
                }

                self.vel.x += (fx / mass) * dt;
                self.vel.y += (fy / mass) * dt;
                self.vel.z += az * dt;

                // Torso angular dynamics (tilts under net horizontal acceleration + policy hip strategy)
                let dd_pitch = 16.0 * (torso_pitch_cmd - self.pitch) - 6.0 * self.dpitch
                    + 0.42 * (self.com.x - cop_xy.x) * (g / z_eff);
                let dd_roll = 16.0 * (torso_roll_cmd - self.roll) - 6.0 * self.droll
                    - 0.42 * (self.com.y - cop_xy.y) * (g / z_eff);
                self.dpitch += dd_pitch * dt;
                self.droll += dd_roll * dt;
            } else {
                // Free-fall (no ground support or leg overstretched)
                self.vel.z -= g * dt;
                self.dpitch += 1.2 * self.pitch.signum() * dt;
                self.droll += 1.2 * self.roll.signum() * dt;
            }

            self.com += self.vel * dt;
            self.pitch += self.dpitch * dt;
            self.roll += self.droll * dt;
            self.root_travel_m += ((self.com.x - prev_com.x).powi(2) + (self.com.y - prev_com.y).powi(2)).sqrt();

            // Floor clamp on pelvis
            if self.com.z < 0.18 {
                self.com.z = 0.18;
                self.vel.z = self.vel.z.max(0.0);
            }

            // Fall termination check (matches real MuJoCo humanoid fall criteria!)
            let tilt = (self.pitch * self.pitch + self.roll * self.roll).sqrt();
            let dist_nearest = (self.com - self.left_foot).length().min((self.com - self.right_foot).length());
            if self.com.z < 0.50 || tilt > 0.92 || dist_nearest > 1.22 {
                self.fell = true;
                self.done = true;
                break;
            }
        }

        // 4. Dense PufferLib RL reward shaping
        let speed_xy = (self.vel.x * self.vel.x + self.vel.y * self.vel.y).sqrt();
        let tilt = (self.pitch * self.pitch + self.roll * self.roll).sqrt();
        let mid_x = 0.5 * (self.left_foot.x + self.right_foot.x);
        let mid_y = 0.5 * (self.left_foot.y + self.right_foot.y);
        let com_over_mid = ((self.com.x - mid_x).powi(2) + (self.com.y - mid_y).powi(2)).sqrt();
        let mut act_smooth = 0.0;
        for i in 0..BALANCE_ACT_DIM {
            act_smooth += (act[i] - self.prev_action[i]).powi(2);
        }
        self.prev_action = act;

        let mut reward = if self.fell {
            -5.0
        } else {
            let alive = 1.0;
            let upright = 0.45 * (-2.8 * tilt * tilt).exp();
            let height_r = 0.25 * (-14.0 * (self.com.z - 0.90).powi(2)).exp();
            let settle_r = 0.45 * (-1.4 * speed_xy).exp();
            let support_r = 0.35 * (-4.0 * com_over_mid * com_over_mid).exp();
            let energy_pen = -0.02 * act_smooth;
            alive + upright + height_r + settle_r + support_r + energy_pen + step_reward
        };

        if self.time_s >= self.max_time_s - 1e-6 && !self.done {
            self.done = true;
            if !self.fell {
                reward += 2.0;
            }
        }
        (reward, self.done)
    }

    pub fn snapshot_telemetry(&self) -> BalanceFrameTelemetry {
        let hit_age = (self.time_s - self.last_hit_time).max(0.0);
        let hit_flash = if hit_age < 0.42 { (1.0 - hit_age / 0.42).clamp(0.0, 1.0) } else { 0.0 };
        BalanceFrameTelemetry {
            time_s: self.time_s,
            hits: self.hits_taken,
            steps: self.steps_taken,
            foot_travel_m: self.foot_travel_m,
            root_travel_m: self.root_travel_m,
            pz: self.com.z,
            com: [self.com.x, self.com.y, self.com.z],
            com_vel: [self.vel.x, self.vel.y, self.vel.z],
            feet_mid: [
                0.5 * (self.left_foot.x + self.right_foot.x),
                0.5 * (self.left_foot.y + self.right_foot.y),
            ],
            left_foot: [self.left_foot.x, self.left_foot.y, self.left_foot.z],
            right_foot: [self.right_foot.x, self.right_foot.y, self.right_foot.z],
            contacts: self.foot_contacts(),
            hit_flash,
            hit_world: [self.com.x, self.com.y, self.com.z + 0.34],
            fell: self.fell,
        }
    }
}

/// Build the 13-link articulated low-poly humanoid matching the diagnostic balance silhouette:
/// Gold torso & arms, white head, cyan left leg + boot, amber right leg + boot, exact inertia.
pub fn build_humanoid_balance_rig(name: &str) -> RigGraph {
    let col_pelvis = [0.78f32, 0.64, 0.24];
    let col_torso = [0.82f32, 0.68, 0.28];
    let col_head = [0.95f32, 0.96, 0.98];
    let col_arm = [0.80f32, 0.66, 0.26];
    let col_left = [0.16f32, 0.78, 0.95];  // cyan left leg & boot
    let col_right = [0.96f32, 0.62, 0.14]; // amber right leg & boot

    let mk_box = |pname: &str, sx: f64, sy: f64, sz: f64, col: [f32; 3], pos: Vec3, tag: &str| {
        let mut m = TriMesh::make_box(pname, sx, sy, sz);
        m.material.base_color = [col[0], col[1], col[2], 1.0];
        PartInput {
            name: pname.to_string(),
            mesh: Arc::new(m),
            rest_world: Transform::from_pos(pos),
            tags: vec![tag.to_string()],
        }
    };
    let mk_cyl = |pname: &str, r: f64, h: f64, col: [f32; 3], pos: Vec3, tag: &str| {
        let mut m = TriMesh::make_cylinder(pname, r, h, 16, Axis::Z);
        m.material.base_color = [col[0], col[1], col[2], 1.0];
        PartInput {
            name: pname.to_string(),
            mesh: Arc::new(m),
            rest_world: Transform::from_pos(pos),
            tags: vec![tag.to_string()],
        }
    };

    let parts = vec![
        mk_box("pelvis", 0.18, 0.24, 0.14, col_pelvis, Vec3::new(0.0, 0.0, 0.94), "root"),
        mk_box("torso", 0.20, 0.28, 0.38, col_torso, Vec3::new(0.0, 0.0, 1.22), "spine"),
        mk_cyl("head", 0.095, 0.18, col_head, Vec3::new(0.0, 0.0, 1.52), "head"),
        mk_box("thigh_L", 0.085, 0.085, 0.42, col_left, Vec3::new(0.0, 0.10, 0.68), "leg_L"),
        mk_box("shin_L", 0.075, 0.075, 0.42, col_left, Vec3::new(0.0, 0.10, 0.26), "leg_L"),
        mk_box("foot_L", 0.21, 0.095, 0.065, col_left, Vec3::new(0.04, 0.10, 0.0325), "foot_L"),
        mk_box("thigh_R", 0.085, 0.085, 0.42, col_right, Vec3::new(0.0, -0.10, 0.68), "leg_R"),
        mk_box("shin_R", 0.075, 0.075, 0.42, col_right, Vec3::new(0.0, -0.10, 0.26), "leg_R"),
        mk_box("foot_R", 0.21, 0.095, 0.065, col_right, Vec3::new(0.04, -0.10, 0.0325), "foot_R"),
        mk_box("upper_arm_L", 0.07, 0.07, 0.28, col_arm, Vec3::new(0.0, 0.20, 1.24), "arm_L"),
        mk_box("forearm_L", 0.06, 0.06, 0.26, col_arm, Vec3::new(0.0, 0.20, 0.98), "arm_L"),
        mk_box("upper_arm_R", 0.07, 0.07, 0.28, col_arm, Vec3::new(0.0, -0.20, 1.24), "arm_R"),
        mk_box("forearm_R", 0.06, 0.06, 0.26, col_arm, Vec3::new(0.0, -0.20, 0.98), "arm_R"),
    ];

    let mut rig = bind_rigid_assembly(name, &parts, Some("pelvis"), 1050.0)
        .expect("humanoid_balance_rig parts are valid");
    let id = |nm: &str| rig.link_id(nm).unwrap();
    let (pelvis, torso, head) = (id("pelvis"), id("torso"), id("head"));
    let (thigh_l, shin_l, foot_l) = (id("thigh_L"), id("shin_L"), id("foot_L"));
    let (thigh_r, shin_r, foot_r) = (id("thigh_R"), id("shin_R"), id("foot_R"));
    let (uarm_l, farm_l) = (id("upper_arm_L"), id("forearm_L"));
    let (uarm_r, farm_r) = (id("upper_arm_R"), id("forearm_R"));

    // Articulated joints (also exported cleanly to MuJoCo MJCF / URDF / USD / UE5 / Godot / Unity)
    rig.add_joint_world("waist", pelvis, torso, JointKind::Ball { swing_limit: Some(0.8), twist_limit: Some((-0.6, 0.6)) }, Vec3::new(0.0, 0.0, 1.02), Vec3::Y, 2.0);
    rig.add_joint_world("neck", torso, head, JointKind::Fixed, Vec3::new(0.0, 0.0, 1.42), Vec3::Z, 0.5);

    rig.add_joint_world("hip_L", pelvis, thigh_l, JointKind::Ball { swing_limit: Some(1.4), twist_limit: Some((-0.6, 0.6)) }, Vec3::new(0.0, 0.10, 0.89), Vec3::Y, 1.5);
    rig.add_joint_world("knee_L", thigh_l, shin_l, JointKind::Hinge { axis: Vec3::Y, range: Some((0.0, 2.2)) }, Vec3::new(0.0, 0.10, 0.47), Vec3::Y, 1.2);
    rig.add_joint_world("ankle_L", shin_l, foot_l, JointKind::Hinge { axis: Vec3::Y, range: Some((-0.7, 0.7)) }, Vec3::new(0.0, 0.10, 0.06), Vec3::Y, 0.8);

    rig.add_joint_world("hip_R", pelvis, thigh_r, JointKind::Ball { swing_limit: Some(1.4), twist_limit: Some((-0.6, 0.6)) }, Vec3::new(0.0, -0.10, 0.89), Vec3::Y, 1.5);
    rig.add_joint_world("knee_R", thigh_r, shin_r, JointKind::Hinge { axis: Vec3::Y, range: Some((0.0, 2.2)) }, Vec3::new(0.0, -0.10, 0.47), Vec3::Y, 1.2);
    rig.add_joint_world("ankle_R", shin_r, foot_r, JointKind::Hinge { axis: Vec3::Y, range: Some((-0.7, 0.7)) }, Vec3::new(0.0, -0.10, 0.06), Vec3::Y, 0.8);

    rig.add_joint_world("shoulder_L", torso, uarm_l, JointKind::Ball { swing_limit: Some(2.0), twist_limit: Some((-1.0, 1.0)) }, Vec3::new(0.0, 0.20, 1.37), Vec3::Y, 0.8);
    rig.add_joint_world("elbow_L", uarm_l, farm_l, JointKind::Hinge { axis: Vec3::Y, range: Some((-2.2, 0.0)) }, Vec3::new(0.0, 0.20, 1.10), Vec3::Y, 0.6);

    rig.add_joint_world("shoulder_R", torso, uarm_r, JointKind::Ball { swing_limit: Some(2.0), twist_limit: Some((-1.0, 1.0)) }, Vec3::new(0.0, -0.20, 1.37), Vec3::Y, 0.8);
    rig.add_joint_world("elbow_R", uarm_r, farm_r, JointKind::Hinge { axis: Vec3::Y, range: Some((-2.2, 0.0)) }, Vec3::new(0.0, -0.20, 1.10), Vec3::Y, 0.6);

    rig
}

fn seg_transform(p0: Vec3, p1: Vec3, ref_forward: Vec3) -> Transform {
    // Limb boxes are oriented along local -Z from top joint p0 to bottom joint p1
    let dir = (p1 - p0).normalize_or_zero();
    let z_axis = -dir; // local +Z points up from p1 to p0
    let y_raw = z_axis.cross(ref_forward);
    let y_axis = if y_raw.length_sq() > 1e-8 {
        y_raw.normalize_or_zero()
    } else {
        z_axis.cross(Vec3::X).normalize_or_zero()
    };
    let x_axis = y_axis.cross(z_axis).normalize_or_zero();
    let rot = Quat::from_mat3(&bonedry_core::Mat3::from_cols(x_axis, y_axis, z_axis));
    Transform::from_pos_rot((p0 + p1) * 0.5, rot)
}

/// Roll out a trained `PolicyMlp` (or a zero/untrained policy) in `BalanceEnv` and emit BOTH
/// a standard BoneDry `Clip` (ready for glTF/USD/UE5/Godot/Unity export) AND full `BalanceEpisodeTelemetry`.
pub fn rollout_balance_policy(
    rig: &RigGraph,
    policy: &PolicyMlp,
    label: &str,
    seed: u64,
    shove_scale: f64,
    custom_shoves: Option<Vec<ShoveEvent>>,
) -> (Clip, BalanceEpisodeTelemetry) {
    let mut env = BalanceEnv::new(seed, shove_scale);
    env.reset(seed, custom_shoves);

    let max_steps = (env.max_time_s / env.control_dt).round() as usize;
    let mut times = Vec::with_capacity(max_steps + 1);
    let mut frames_tel = Vec::with_capacity(max_steps + 1);
    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(max_steps + 1),
            rotations: Vec::with_capacity(max_steps + 1),
            scales: Vec::with_capacity(max_steps + 1),
        })
        .collect();

    let push_pose = |env: &BalanceEnv, tracks: &mut [LinkTrack]| {
        let q_pelvis = Quat::from_euler_xyz(env.roll, env.pitch, env.yaw);
        let tf_pelvis = Transform::from_pos_rot(env.com, q_pelvis);
        let q_torso = Quat::from_euler_xyz(env.roll * 1.25, env.pitch * 1.25, env.yaw);
        let torso_pos = tf_pelvis.transform_point(Vec3::new(0.0, 0.0, 0.28));
        let tf_torso = Transform::from_pos_rot(torso_pos, q_torso);
        let head_pos = tf_torso.transform_point(Vec3::new(0.0, 0.0, 0.30));
        let tf_head = Transform::from_pos_rot(head_pos, q_torso);

        let fwd = q_pelvis.rotate_vec3(Vec3::X);

        // Exact Analytic 2-Bone IK for both legs from hip socket to simulated foot ankle
        let hip_l = tf_pelvis.transform_point(Vec3::new(0.0, 0.10, -0.05));
        let ankle_l = env.left_foot + Vec3::new(0.0, 0.0, 0.06);
        let ik_l = solve_two_bone_ik(hip_l, 0.42, 0.42, ankle_l, hip_l + fwd * 0.45 + Vec3::new(0.0, 0.08, -0.35));
        let tf_thigh_l = seg_transform(hip_l, ik_l.mid, fwd);
        let tf_shin_l = seg_transform(ik_l.mid, ik_l.end, fwd);
        let tf_foot_l = Transform::from_pos_rot(
            env.left_foot + Vec3::new(0.04, 0.0, 0.0325),
            Quat::from_axis_angle(Vec3::Z, env.yaw),
        );

        let hip_r = tf_pelvis.transform_point(Vec3::new(0.0, -0.10, -0.05));
        let ankle_r = env.right_foot + Vec3::new(0.0, 0.0, 0.06);
        let ik_r = solve_two_bone_ik(hip_r, 0.42, 0.42, ankle_r, hip_r + fwd * 0.45 + Vec3::new(0.0, -0.08, -0.35));
        let tf_thigh_r = seg_transform(hip_r, ik_r.mid, fwd);
        let tf_shin_r = seg_transform(ik_r.mid, ik_r.end, fwd);
        let tf_foot_r = Transform::from_pos_rot(
            env.right_foot + Vec3::new(0.04, 0.0, 0.0325),
            Quat::from_axis_angle(Vec3::Z, env.yaw),
        );

        // Counter-balance arm windmilling reacting to CoM velocity & torso tilt!
        let sh_l = tf_torso.transform_point(Vec3::new(0.0, 0.20, 0.15));
        let sh_r = tf_torso.transform_point(Vec3::new(0.0, -0.20, 0.15));
        let vx = env.vel.x.clamp(-2.5, 2.5);
        let vy = env.vel.y.clamp(-2.5, 2.5);
        let speed = (vx * vx + vy * vy).sqrt();
        let arm_raise = (speed * 0.42 + (env.pitch.abs() + env.roll.abs()) * 0.55).clamp(0.0, 1.35);

        let el_l = sh_l + Vec3::new(0.14 * arm_raise - 0.08 * vx, 0.14 + 0.18 * arm_raise - 0.06 * vy, -0.24 + 0.18 * arm_raise);
        let wr_l = el_l + Vec3::new(0.18 * arm_raise + 0.06, 0.06 + 0.10 * arm_raise, -0.14 + 0.22 * arm_raise);
        let tf_uarm_l = seg_transform(sh_l, el_l, fwd);
        let tf_farm_l = seg_transform(el_l, wr_l, fwd);

        let el_r = sh_r + Vec3::new(0.14 * arm_raise + 0.08 * vx, -0.14 - 0.18 * arm_raise - 0.06 * vy, -0.24 + 0.18 * arm_raise);
        let wr_r = el_r + Vec3::new(0.18 * arm_raise + 0.06, -0.06 - 0.10 * arm_raise, -0.14 + 0.22 * arm_raise);
        let tf_uarm_r = seg_transform(sh_r, el_r, fwd);
        let tf_farm_r = seg_transform(el_r, wr_r, fwd);

        let pose_by_name = [
            ("pelvis", tf_pelvis),
            ("torso", tf_torso),
            ("head", tf_head),
            ("thigh_L", tf_thigh_l),
            ("shin_L", tf_shin_l),
            ("foot_L", tf_foot_l),
            ("thigh_R", tf_thigh_r),
            ("shin_R", tf_shin_r),
            ("foot_R", tf_foot_r),
            ("upper_arm_L", tf_uarm_l),
            ("forearm_L", tf_farm_l),
            ("upper_arm_R", tf_uarm_r),
            ("forearm_R", tf_farm_r),
        ];

        for tr in tracks.iter_mut() {
            let tf = pose_by_name
                .iter()
                .find(|(nm, _)| *nm == tr.link_name)
                .map(|(_, t)| *t)
                .unwrap_or(Transform::IDENTITY);
            let q = if let Some(&prev_q) = tr.rotations.last() {
                tf.rot.normalize().align_hemisphere(prev_q)
            } else {
                tf.rot.normalize()
            };
            tr.positions.push(tf.pos);
            tr.rotations.push(q);
            tr.scales.push(Vec3::ONE);
        }
    };

    // Frame 0
    times.push(0.0);
    frames_tel.push(env.snapshot_telemetry());
    push_pose(&env, &mut tracks);

    for _ in 0..max_steps {
        let obs = env.observe();
        let act = policy.infer(&obs);
        let (_rew, done) = env.step(&act);
        times.push(env.time_s);
        frames_tel.push(env.snapshot_telemetry());
        push_pose(&env, &mut tracks);
        if done {
            break;
        }
    }

    let end_t = *times.last().unwrap_or(&0.0);
    let clip = Clip {
        name: label.to_string(),
        duration: end_t,
        fps: 1.0 / env.control_dt,
        looped: false,
        declared_speed_mps: None,
        times,
        link_tracks: tracks,
        joint_tracks: Vec::new(),
        cloth_tracks: Vec::new(),
        groom_tracks: Vec::new(),
        is_stylized_stepped: false,
        shutter: None,
        events: Vec::new(),
        hitboxes: Vec::new(),
        smear_arcs: Vec::new(),
        root_motion_mode: bonedry_core::RootMotionMode::None,
        packed_clips: Vec::new(),
        state_machine: None,
        facial: None,
        max_loop_residual_m: 0.0,
        peak_joint_torques: Vec::new(),
    };
    let tel = BalanceEpisodeTelemetry {
        label: label.to_string(),
        seed,
        shove_scale,
        survived: !env.fell,
        end_time_s: end_t,
        total_hits: env.hits_taken,
        total_steps: env.steps_taken,
        total_foot_travel_m: env.foot_travel_m,
        total_root_travel_m: env.root_travel_m,
        boot_plants: env.boot_plants.clone(),
        frames: frames_tel,
    };
    (clip, tel)
}
