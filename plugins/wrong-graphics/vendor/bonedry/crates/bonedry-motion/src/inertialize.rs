use bonedry_core::{Clip, LinkTrack, Quat, Vec3};

/// David Bollo (*Gears of War 4*, SIGGRAPH 2017 / GDC 2018) non-overshooting quintic inertializer.
/// Decays scalar offset `x0 >= 0` with initial velocity `v0` to `x(t1) = x'(t1) = x''(t1) = 0`
/// without ever crossing zero (`x(t) >= 0` for all `t >= 0`).
#[derive(Debug, Clone, Copy)]
pub struct QuinticInertializer {
    pub x0: f64,
    pub v0: f64,
    pub t1: f64,
    a: f64,
    b: f64,
    c: f64,
}

impl QuinticInertializer {
    pub fn new(x0: f64, v0: f64, duration: f64) -> Self {
        let x0 = x0.max(0.0);
        if x0 < 1e-12 || duration <= 1e-6 {
            return Self { x0: 0.0, v0: 0.0, t1: 0.0, a: 0.0, b: 0.0, c: 0.0 };
        }
        // Proven non-overshoot duration clamp:
        // with a0 = 0 and k = v0*t1/x0 >= -2.5, x(u) >= x0*(1-u)^4*(1 + 1.5*u) >= 0 for all u in [0,1].
        let mut t1 = duration;
        if v0 < -1e-9 {
            let max_t1 = -2.5 * x0 / v0;
            t1 = t1.min(max_t1);
        }
        t1 = t1.max(1e-5);

        let t2 = t1 * t1;
        let t3 = t2 * t1;
        let t4 = t3 * t1;
        let t5 = t4 * t1;

        let a = -(6.0 * v0 * t1 + 12.0 * x0) / (2.0 * t5);
        let b = (16.0 * v0 * t1 + 30.0 * x0) / (2.0 * t4);
        let c = -(12.0 * v0 * t1 + 20.0 * x0) / (2.0 * t3);
        Self { x0, v0, t1, a, b, c }
    }

    #[inline]
    pub fn eval(&self, t: f64) -> f64 {
        if t <= 0.0 {
            return self.x0;
        }
        if t >= self.t1 || self.t1 <= 0.0 {
            return 0.0;
        }
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        let t5 = t4 * t;
        self.a * t5 + self.b * t4 + self.c * t3 + self.v0 * t + self.x0
    }

    #[inline]
    pub fn eval_vel(&self, t: f64) -> f64 {
        if t <= 0.0 {
            return self.v0;
        }
        if t >= self.t1 || self.t1 <= 0.0 {
            return 0.0;
        }
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        5.0 * self.a * t4 + 4.0 * self.b * t3 + 3.0 * self.c * t2 + self.v0
    }
}

/// Splice `clip_a` -> `clip_b` instantaneously at the end of `clip_a`, decaying the initial pose &
/// velocity discontinuity via Bollo non-overshooting quintic inertialization (single-pose cost!).
pub fn transition_inertial_quintic(
    clip_a: &Clip,
    clip_b: &Clip,
    transition_duration: f64,
    name: impl Into<String>,
) -> Clip {
    let fps = clip_b.fps.max(clip_a.fps).max(30.0);
    let total_dur = clip_a.duration + clip_b.duration;
    let mut out = Clip::new(name, total_dur, fps, false);
    let n_out = out.num_frames();
    let split_t = clip_a.duration;
    let dt_probe = (1.0 / fps).min(0.02);

    let mut tracks = Vec::with_capacity(clip_b.link_tracks.len());

    for tb in &clip_b.link_tracks {
        let lid = tb.link_id;
        // Measure outgoing pose & velocity at end of clip_a, incoming at start of clip_b
        let pose_a_end = clip_a
            .sample_link_pose(lid, split_t)
            .unwrap_or_else(|| clip_b.sample_link_pose(lid, 0.0).unwrap_or_default());
        let pose_a_prev = clip_a
            .sample_link_pose(lid, (split_t - dt_probe).max(0.0))
            .unwrap_or(pose_a_end);
        let pose_b_start = clip_b.sample_link_pose(lid, 0.0).unwrap_or(pose_a_end);
        let pose_b_next = clip_b
            .sample_link_pose(lid, dt_probe.min(clip_b.duration))
            .unwrap_or(pose_b_start);

        let v_a = (pose_a_end.pos - pose_a_prev.pos) / dt_probe;
        let v_b = (pose_b_next.pos - pose_b_start.pos) / dt_probe;
        let x0_vec = pose_a_end.pos - pose_b_start.pos;
        let x0_len = x0_vec.length();
        let x0_dir = if x0_len > 1e-9 { x0_vec / x0_len } else { Vec3::ZERO };
        let v0_pos = (v_a - v_b).dot(x0_dir);
        let pos_inert = QuinticInertializer::new(x0_len, v0_pos, transition_duration);

        let w_a = pose_a_end.rot.mul(pose_a_prev.rot.conjugate()).log_so3() / dt_probe;
        let w_b = pose_b_next.rot.mul(pose_b_start.rot.conjugate()).log_so3() / dt_probe;
        let q0_off = pose_a_end.rot.mul(pose_b_start.rot.conjugate()).normalize();
        let r0_vec = q0_off.log_so3();
        let r0_len = r0_vec.length();
        let r0_dir = if r0_len > 1e-9 { r0_vec / r0_len } else { Vec3::ZERO };
        let v0_rot = (w_a - w_b).dot(r0_dir);
        let rot_inert = QuinticInertializer::new(r0_len, v0_rot, transition_duration);

        let mut positions = Vec::with_capacity(n_out);
        let mut rotations = Vec::with_capacity(n_out);
        let mut scales = Vec::with_capacity(n_out);

        for &t in &out.times {
            let (p, q, s) = if t <= split_t {
                let tf = clip_a.sample_link_pose(lid, t).unwrap_or(pose_a_end);
                (tf.pos, tf.rot, tf.scale)
            } else {
                let tb_local = (t - split_t).clamp(0.0, clip_b.duration);
                let tf_b = clip_b.sample_link_pose(lid, tb_local).unwrap_or(pose_b_start);
                let p_off = x0_dir * pos_inert.eval(tb_local);
                let r_off = Quat::exp_so3(r0_dir * rot_inert.eval(tb_local));
                (tf_b.pos + p_off, r_off.mul(tf_b.rot).normalize(), tf_b.scale)
            };
            let q_aligned = if let Some(&prev) = rotations.last() {
                q.align_hemisphere(prev)
            } else {
                q
            };
            positions.push(p);
            rotations.push(q_aligned);
            scales.push(s);
        }

        tracks.push(LinkTrack {
            link_id: lid,
            link_name: tb.link_name.clone(),
            positions,
            rotations,
            scales,
        });
    }

    out.link_tracks = tracks;
    out
}
