use bonedry_core::{Quat, Transform, Vec3};
use std::f64::consts::FRAC_PI_2;

/// Exact orthonormal rotation mapping BoneDry RH Z-up -> glTF RH Y-up:
/// `(x, y, z) -> (x, z, -y)` (-90 deg about +X, det = +1, preserves winding).
#[inline]
pub fn z_up_to_gltf_vec3(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, -v.y)
}

/// Exact inverse mapping glTF RH Y-up -> BoneDry RH Z-up:
/// `(x, y, z) -> (x, -z, y)` (+90 deg about +X, det = +1).
#[inline]
pub fn gltf_to_z_up_vec3(v: Vec3) -> Vec3 {
    Vec3::new(v.x, -v.z, v.y)
}

#[inline]
pub fn z_up_to_gltf_quat(q: Quat) -> Quat {
    let r = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
    r.mul(q).mul(r.conjugate()).normalize()
}

#[inline]
pub fn gltf_to_z_up_quat(q: Quat) -> Quat {
    let r = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
    r.mul(q).mul(r.conjugate()).normalize()
}

#[inline]
pub fn z_up_to_gltf_transform(tf: &Transform) -> Transform {
    Transform {
        pos: z_up_to_gltf_vec3(tf.pos),
        rot: z_up_to_gltf_quat(tf.rot),
        scale: Vec3::new(tf.scale.x, tf.scale.z, tf.scale.y),
    }
}

#[inline]
pub fn gltf_to_z_up_transform(tf: &Transform) -> Transform {
    Transform {
        pos: gltf_to_z_up_vec3(tf.pos),
        rot: gltf_to_z_up_quat(tf.rot),
        scale: Vec3::new(tf.scale.x, tf.scale.z, tf.scale.y),
    }
}
