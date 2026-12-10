//! 2D Spline/Path IK and Aim/Transform Constraints (Spine & Godot 2D compatible).

use bonedry_core::d2::angle_diff;
use bonedry_core::{
    PathConstraint2D, PathSpacing2D, Rig2D, Rot2, Transform2D, TransformConstraint2D, Vec2,
};

fn sample_polyline_arc(points: &[Vec2], closed: bool, s: f64) -> (Vec2, Vec2) {
    let n = points.len();
    if n == 0 {
        return (Vec2::ZERO, Vec2::X);
    }
    if n == 1 {
        return (points[0], Vec2::X);
    }
    let seg_count = if closed { n } else { n - 1 };
    let mut seg_lens = Vec::with_capacity(seg_count);
    let mut total = 0.0;
    for i in 0..seg_count {
        let l = points[i].distance(points[(i + 1) % n]);
        seg_lens.push(l);
        total += l;
    }
    if total <= 1e-12 {
        return (points[0], Vec2::X);
    }

    let mut d = if closed {
        s.rem_euclid(total)
    } else {
        s.clamp(0.0, total)
    };
    for i in 0..seg_count {
        let l = seg_lens[i];
        if d <= l || i + 1 == seg_count {
            let a = points[i];
            let b = points[(i + 1) % n];
            let t = if l > 1e-12 { (d / l).clamp(0.0, 1.0) } else { 0.0 };
            let tan = (b - a).normalize_or_zero();
            let tan = if tan.length_sq() < 0.5 { Vec2::X } else { tan };
            return (a.lerp(b, t), tan);
        }
        d -= l;
    }
    (points[n - 1], Vec2::X)
}

/// Evaluate a [`PathConstraint2D`], distributing the bone chain smoothly along the spline path
/// with exact arc-length parameterization.
pub fn apply_path_constraint_2d(
    rig: &Rig2D,
    constraint: &PathConstraint2D,
    poses: &mut [Transform2D],
) {
    if constraint.bones.is_empty() || constraint.points.len() < 2 {
        return;
    }
    // Smooth input control points via 1-step Chaikin subdivision for curve continuity
    let mut curve = constraint.points.clone();
    if curve.len() >= 3 {
        let mut smooth = Vec::with_capacity(curve.len() * 2);
        let n = curve.len();
        if !constraint.closed {
            smooth.push(curve[0]);
        }
        let segs = if constraint.closed { n } else { n - 1 };
        for i in 0..segs {
            let a = curve[i];
            let b = curve[(i + 1) % n];
            smooth.push(a.lerp(b, 0.25));
            smooth.push(a.lerp(b, 0.75));
        }
        if !constraint.closed {
            smooth.push(curve[n - 1]);
        }
        curve = smooth;
    }

    let segs = if constraint.closed {
        curve.len()
    } else {
        curve.len().saturating_sub(1)
    };
    let total_len: f64 = (0..segs)
        .map(|i| curve[i].distance(curve[(i + 1) % curve.len()]))
        .sum();
    if total_len <= 1e-9 {
        return;
    }

    let mix = constraint.mix.clamp(0.0, 1.0);
    let mut cursor = match constraint.spacing {
        PathSpacing2D::Length => constraint.position_offset,
        PathSpacing2D::Percent => constraint.position_offset * total_len,
    };

    for &bid in &constraint.bones {
        let len = rig.links[bid.0].bone_length.unwrap_or(0.15).max(1e-4);
        let (head, tan_h) = sample_polyline_arc(&curve, constraint.closed, cursor);
        let (tail, _) = sample_polyline_arc(&curve, constraint.closed, cursor + len);
        let dir = (tail - head).normalize_or_zero();
        let rot_path = if dir.length_sq() > 0.5 {
            Rot2::from_angle(dir.angle())
        } else {
            Rot2::from_angle(tan_h.angle())
        };
        let cur = poses[bid.0];
        poses[bid.0] = Transform2D {
            pos: cur.pos.lerp(head, mix),
            rot: cur.rot.slerp(rot_path, mix),
            scale: cur.scale,
            shear: cur.shear,
        };
        cursor += len;
    }
}

/// Apply all declarative [`TransformConstraint2D`] (aim / look-at / copy transform) on `poses`.
pub fn apply_transform_constraints_2d(
    constraints: &[TransformConstraint2D],
    poses: &mut [Transform2D],
) {
    for c in constraints {
        let target = poses[c.target.0];
        let mut bone = poses[c.bone.0];
        if c.pos_mix > 0.0 {
            bone.pos = bone.pos.lerp(target.pos, c.pos_mix.clamp(0.0, 1.0));
        }
        if c.aim && c.rot_mix > 0.0 {
            let dir = target.pos - bone.pos;
            if dir.length_sq() > 1e-12 {
                let desired = dir.angle() + c.offset_angle;
                let cur_a = bone.rot.angle();
                let next_a = cur_a + angle_diff(cur_a, desired) * c.rot_mix.clamp(0.0, 1.0);
                bone.rot = Rot2::from_angle(next_a);
            }
        } else if c.rot_mix > 0.0 {
            let desired = target.rot.angle() + c.offset_angle;
            let cur_a = bone.rot.angle();
            let next_a = cur_a + angle_diff(cur_a, desired) * c.rot_mix.clamp(0.0, 1.0);
            bone.rot = Rot2::from_angle(next_a);
        }
        if c.scale_mix > 0.0 {
            bone.scale = bone.scale.lerp(target.scale, c.scale_mix.clamp(0.0, 1.0));
        }
        poses[c.bone.0] = bone;
    }
}
