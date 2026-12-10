use crate::inertialize::QuinticInertializer;
use bonedry_core::{Clip2D, LinkTrack2D, Vec2};

/// Splice `clip_a` into `clip_b` over `blend_duration` seconds using Bollo (2017)
/// non-overshooting quintic polynomial inertialization on `R^2 x SO(2)` + scale/shear.
#[must_use]
pub fn transition_inertial_quintic_2d(
    clip_a: &Clip2D,
    clip_b: &Clip2D,
    name: impl Into<String>,
    blend_duration: f64,
) -> Clip2D {
    let fps = clip_a.fps.max(clip_b.fps).max(1.0);
    let blend = blend_duration.clamp(1.0 / fps, clip_b.duration.max(1.0 / fps));
    let total_dur = clip_a.duration + clip_b.duration;
    let mut out = Clip2D::new(name, total_dur, fps, false);

    let n_a = clip_a.num_frames();
    let dt_a = if n_a >= 2 {
        (clip_a.times[n_a - 1] - clip_a.times[n_a - 2]).max(1e-6)
    } else {
        1.0 / fps
    };
    let n_b = clip_b.num_frames();
    let dt_b = if n_b >= 2 {
        (clip_b.times[1] - clip_b.times[0]).max(1e-6)
    } else {
        1.0 / fps
    };

    for tr_a in &clip_a.link_tracks {
        let Some(tr_b) = clip_b.link_tracks.iter().find(|t| t.link_id == tr_a.link_id) else {
            continue;
        };

        let p_a_end = *tr_a.positions.last().unwrap_or(&Vec2::ZERO);
        let p_a_prev = if n_a >= 2 { tr_a.positions[n_a - 2] } else { p_a_end };
        let v_a_end = (p_a_end - p_a_prev) / dt_a;

        let p_b_0 = tr_b.positions[0];
        let p_b_1 = if n_b >= 2 { tr_b.positions[1] } else { p_b_0 };
        let v_b_0 = (p_b_1 - p_b_0) / dt_b;

        let a_a_end = *tr_a.angles.last().unwrap_or(&0.0);
        let a_a_prev = if n_a >= 2 { tr_a.angles[n_a - 2] } else { a_a_end };
        let w_a_end = (a_a_end - a_a_prev) / dt_a;

        let a_b_0 = tr_b.angles[0];
        let a_b_1 = if n_b >= 2 { tr_b.angles[1] } else { a_b_0 };
        let w_b_0 = (a_b_1 - a_b_0) / dt_b;

        let s_a_end = *tr_a.scales.last().unwrap_or(&Vec2::ONE);
        let s_b_0 = tr_b.scales[0];
        let sh_a_end = *tr_a.shears.last().unwrap_or(&Vec2::ZERO);
        let sh_b_0 = tr_b.shears[0];

        let in_px = QuinticInertializer::new(p_a_end.x - p_b_0.x, v_a_end.x - v_b_0.x, blend);
        let in_py = QuinticInertializer::new(p_a_end.y - p_b_0.y, v_a_end.y - v_b_0.y, blend);
        let in_ang = QuinticInertializer::new(a_a_end - a_b_0, w_a_end - w_b_0, blend);
        let in_sx = QuinticInertializer::new(s_a_end.x - s_b_0.x, 0.0, blend);
        let in_sy = QuinticInertializer::new(s_a_end.y - s_b_0.y, 0.0, blend);
        let in_shx = QuinticInertializer::new(sh_a_end.x - sh_b_0.x, 0.0, blend);
        let in_shy = QuinticInertializer::new(sh_a_end.y - sh_b_0.y, 0.0, blend);

        let mut positions = Vec::with_capacity(out.num_frames());
        let mut angles = Vec::with_capacity(out.num_frames());
        let mut scales = Vec::with_capacity(out.num_frames());
        let mut shears = Vec::with_capacity(out.num_frames());

        for &t in &out.times {
            if t <= clip_a.duration {
                let pose = clip_a.sample_link_pose(tr_a.link_id, t).unwrap_or_default();
                positions.push(pose.pos);
                // Sample unwrapped angle directly from clip_a
                let u = (t / clip_a.duration).clamp(0.0, 1.0) * ((n_a - 1) as f64);
                let i0 = (u.floor() as usize).min(n_a - 1);
                let i1 = (i0 + 1).min(n_a - 1);
                let frac = u - (i0 as f64);
                angles.push(tr_a.angles[i0] + (tr_a.angles[i1] - tr_a.angles[i0]) * frac);
                scales.push(pose.scale);
                shears.push(pose.shear);
            } else {
                let tb = (t - clip_a.duration).clamp(0.0, clip_b.duration);
                let pose = clip_b.sample_link_pose(tr_b.link_id, tb).unwrap_or_default();
                let u = (tb / clip_b.duration).clamp(0.0, 1.0) * ((n_b - 1) as f64);
                let i0 = (u.floor() as usize).min(n_b - 1);
                let i1 = (i0 + 1).min(n_b - 1);
                let frac = u - (i0 as f64);
                let base_ang = tr_b.angles[i0] + (tr_b.angles[i1] - tr_b.angles[i0]) * frac;

                positions.push(Vec2::new(
                    pose.pos.x + in_px.eval(tb),
                    pose.pos.y + in_py.eval(tb),
                ));
                angles.push(base_ang + in_ang.eval(tb));
                scales.push(Vec2::new(
                    pose.scale.x + in_sx.eval(tb),
                    pose.scale.y + in_sy.eval(tb),
                ));
                shears.push(Vec2::new(
                    pose.shear.x + in_shx.eval(tb),
                    pose.shear.y + in_shy.eval(tb),
                ));
            }
        }

        out.link_tracks.push(LinkTrack2D {
            link_id: tr_a.link_id,
            link_name: tr_a.link_name.clone(),
            positions,
            angles,
            scales,
            shears,
        });
    }

    out
}
