use serde::{Deserialize, Serialize};
use std::ops::{Add, AddAssign, Div, Mul, MulAssign, Neg, Sub, SubAssign};

#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0, z: 0.0 };
    pub const ONE: Self = Self { x: 1.0, y: 1.0, z: 1.0 };
    pub const X: Self = Self { x: 1.0, y: 0.0, z: 0.0 };
    pub const Y: Self = Self { x: 0.0, y: 1.0, z: 0.0 };
    pub const Z: Self = Self { x: 0.0, y: 0.0, z: 1.0 };

    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub const fn splat(v: f64) -> Self {
        Self { x: v, y: v, z: v }
    }

    #[inline]
    pub fn from_array(a: [f64; 3]) -> Self {
        Self { x: a[0], y: a[1], z: a[2] }
    }

    #[inline]
    pub fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    #[inline]
    pub fn to_f32_array(self) -> [f32; 3] {
        [self.x as f32, self.y as f32, self.z as f32]
    }

    #[inline]
    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    #[inline]
    pub fn cross(self, rhs: Self) -> Self {
        Self {
            x: self.y * rhs.z - self.z * rhs.y,
            y: self.z * rhs.x - self.x * rhs.z,
            z: self.x * rhs.y - self.y * rhs.x,
        }
    }

    #[inline]
    pub fn length_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    pub fn length(self) -> f64 {
        self.length_sq().sqrt()
    }

    #[inline]
    pub fn distance(self, rhs: Self) -> f64 {
        (self - rhs).length()
    }

    #[inline]
    pub fn normalize_or_zero(self) -> Self {
        let len = self.length();
        if len > 1e-15 {
            self / len
        } else {
            Self::ZERO
        }
    }

    #[inline]
    pub fn lerp(self, rhs: Self, t: f64) -> Self {
        self + (rhs - self) * t
    }

    #[inline]
    pub fn min(self, rhs: Self) -> Self {
        Self {
            x: self.x.min(rhs.x),
            y: self.y.min(rhs.y),
            z: self.z.min(rhs.z),
        }
    }

    #[inline]
    pub fn max(self, rhs: Self) -> Self {
        Self {
            x: self.x.max(rhs.x),
            y: self.y.max(rhs.y),
            z: self.z.max(rhs.z),
        }
    }

    #[inline]
    pub fn abs(self) -> Self {
        Self { x: self.x.abs(), y: self.y.abs(), z: self.z.abs() }
    }

    #[inline]
    pub fn comp_mul(self, rhs: Self) -> Self {
        Self { x: self.x * rhs.x, y: self.y * rhs.y, z: self.z * rhs.z }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// Return an arbitrary unit vector orthogonal to `self`.
    pub fn any_orthogonal(self) -> Self {
        let n = self.normalize_or_zero();
        if n.length_sq() < 0.5 {
            return Self::X;
        }
        let other = if n.x.abs() < 0.9 { Self::X } else { Self::Y };
        n.cross(other).normalize_or_zero()
    }
}

impl Add for Vec3 {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self { x: self.x + rhs.x, y: self.y + rhs.y, z: self.z + rhs.z }
    }
}

impl AddAssign for Vec3 {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        self.x += rhs.x;
        self.y += rhs.y;
        self.z += rhs.z;
    }
}

impl Sub for Vec3 {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self { x: self.x - rhs.x, y: self.y - rhs.y, z: self.z - rhs.z }
    }
}

impl SubAssign for Vec3 {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        self.x -= rhs.x;
        self.y -= rhs.y;
        self.z -= rhs.z;
    }
}

impl Mul<f64> for Vec3 {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: f64) -> Self {
        Self { x: self.x * rhs, y: self.y * rhs, z: self.z * rhs }
    }
}

impl Mul<Vec3> for f64 {
    type Output = Vec3;
    #[inline]
    fn mul(self, rhs: Vec3) -> Vec3 {
        Vec3 { x: self * rhs.x, y: self * rhs.y, z: self * rhs.z }
    }
}

impl MulAssign<f64> for Vec3 {
    #[inline]
    fn mul_assign(&mut self, rhs: f64) {
        self.x *= rhs;
        self.y *= rhs;
        self.z *= rhs;
    }
}

impl Div<f64> for Vec3 {
    type Output = Self;
    #[inline]
    fn div(self, rhs: f64) -> Self {
        let inv = 1.0 / rhs;
        Self { x: self.x * inv, y: self.y * inv, z: self.z * inv }
    }
}

impl Neg for Vec3 {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Self { x: -self.x, y: -self.y, z: -self.z }
    }
}

/// Unit quaternion stored in (x, y, z, w) order.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Quat {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Quat {
    pub const IDENTITY: Self = Self { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };

    #[inline]
    pub const fn from_xyzw(x: f64, y: f64, z: f64, w: f64) -> Self {
        Self { x, y, z, w }
    }

    #[inline]
    pub const fn from_wxyz(w: f64, x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z, w }
    }

    #[inline]
    pub fn to_xyzw(self) -> [f64; 4] {
        [self.x, self.y, self.z, self.w]
    }

    #[inline]
    pub fn to_wxyz(self) -> [f64; 4] {
        [self.w, self.x, self.y, self.z]
    }

    #[inline]
    pub fn to_xyzw_f32(self) -> [f32; 4] {
        [self.x as f32, self.y as f32, self.z as f32, self.w as f32]
    }

    #[inline]
    pub fn vec(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    #[inline]
    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z + self.w * rhs.w
    }

    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }

    #[inline]
    pub fn normalize(self) -> Self {
        let n = self.norm();
        if n > 1e-15 {
            Self { x: self.x / n, y: self.y / n, z: self.z / n, w: self.w / n }
        } else {
            Self::IDENTITY
        }
    }

    #[inline]
    pub fn conjugate(self) -> Self {
        Self { x: -self.x, y: -self.y, z: -self.z, w: self.w }
    }

    #[inline]
    pub fn inverse(self) -> Self {
        let n2 = self.norm_sq();
        if n2 > 1e-15 {
            Self {
                x: -self.x / n2,
                y: -self.y / n2,
                z: -self.z / n2,
                w: self.w / n2,
            }
        } else {
            Self::IDENTITY
        }
    }

    #[inline]
    pub fn neg_sign(self) -> Self {
        Self { x: -self.x, y: -self.y, z: -self.z, w: -self.w }
    }

    #[inline]
    pub fn align_hemisphere(self, reference: Self) -> Self {
        if self.dot(reference) < 0.0 {
            self.neg_sign()
        } else {
            self
        }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite() && self.w.is_finite()
    }

    pub fn from_axis_angle(axis: Vec3, angle_rad: f64) -> Self {
        let n = axis.normalize_or_zero();
        if n.length_sq() < 0.5 || angle_rad.abs() < 1e-15 {
            return Self::IDENTITY;
        }
        let half = 0.5 * angle_rad;
        let (s, c) = half.sin_cos();
        Self { x: n.x * s, y: n.y * s, z: n.z * s, w: c }.normalize()
    }

    pub fn from_euler_xyz(rx: f64, ry: f64, rz: f64) -> Self {
        let qx = Self::from_axis_angle(Vec3::X, rx);
        let qy = Self::from_axis_angle(Vec3::Y, ry);
        let qz = Self::from_axis_angle(Vec3::Z, rz);
        qz.mul(qy).mul(qx).normalize()
    }

    pub fn from_rotation_arc(from: Vec3, to: Vec3) -> Self {
        let a = from.normalize_or_zero();
        let b = to.normalize_or_zero();
        let d = a.dot(b).clamp(-1.0, 1.0);
        if d > 1.0 - 1e-12 {
            return Self::IDENTITY;
        }
        if d < -1.0 + 1e-12 {
            let ortho = a.any_orthogonal();
            return Self::from_axis_angle(ortho, std::f64::consts::PI);
        }
        let c = a.cross(b);
        Self { x: c.x, y: c.y, z: c.z, w: 1.0 + d }.normalize()
    }

    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            x: self.w * rhs.x + self.x * rhs.w + self.y * rhs.z - self.z * rhs.y,
            y: self.w * rhs.y - self.x * rhs.z + self.y * rhs.w + self.z * rhs.x,
            z: self.w * rhs.z + self.x * rhs.y - self.y * rhs.x + self.z * rhs.w,
            w: self.w * rhs.w - self.x * rhs.x - self.y * rhs.y - self.z * rhs.z,
        }
    }

    #[inline]
    pub fn rotate_vec3(self, v: Vec3) -> Vec3 {
        let qv = self.vec();
        let t = qv.cross(v) * 2.0;
        v + t * self.w + qv.cross(t)
    }

    /// Shortest-arc SLERP.
    pub fn slerp(self, mut rhs: Self, t: f64) -> Self {
        let mut d = self.dot(rhs);
        if d < 0.0 {
            rhs = rhs.neg_sign();
            d = -d;
        }
        d = d.clamp(-1.0, 1.0);
        if d > 0.999995 {
            return Self {
                x: self.x + t * (rhs.x - self.x),
                y: self.y + t * (rhs.y - self.y),
                z: self.z + t * (rhs.z - self.z),
                w: self.w + t * (rhs.w - self.w),
            }
            .normalize();
        }
        let theta = d.acos();
        let sin_theta = theta.sin();
        let s0 = ((1.0 - t) * theta).sin() / sin_theta;
        let s1 = (t * theta).sin() / sin_theta;
        Self {
            x: s0 * self.x + s1 * rhs.x,
            y: s0 * self.y + s1 * rhs.y,
            z: s0 * self.z + s1 * rhs.z,
            w: s0 * self.w + s1 * rhs.w,
        }
        .normalize()
    }

    /// Exact shortest-arc rotation angle between two unit quaternions in [0, pi].
    pub fn angle_between(self, rhs: Self) -> f64 {
        let d = self.dot(rhs).abs().clamp(0.0, 1.0);
        2.0 * d.acos()
    }

    /// Map unit quaternion to so(3) rotation vector (axis * angle in [-pi, pi]).
    pub fn log_so3(self) -> Vec3 {
        let q = if self.w < 0.0 { self.neg_sign() } else { self };
        let v = q.vec();
        let v_len = v.length();
        if v_len < 1e-12 {
            // Small-angle Taylor series: 2 * v / w
            if q.w.abs() > 1e-12 {
                v * (2.0 / q.w)
            } else {
                Vec3::ZERO
            }
        } else {
            let angle = 2.0 * v_len.atan2(q.w);
            v * (angle / v_len)
        }
    }

    /// Map so(3) rotation vector (axis * angle) to unit quaternion.
    pub fn exp_so3(v: Vec3) -> Self {
        let angle = v.length();
        if angle < 1e-12 {
            Self { x: 0.5 * v.x, y: 0.5 * v.y, z: 0.5 * v.z, w: 1.0 }.normalize()
        } else {
            let half = 0.5 * angle;
            let s = half.sin() / angle;
            Self { x: v.x * s, y: v.y * s, z: v.z * s, w: half.cos() }.normalize()
        }
    }

    /// Decompose `self` into (swing, twist) around unit `axis` such that `self == swing * twist`.
    pub fn swing_twist(self, axis: Vec3) -> (Self, Self) {
        let u = axis.normalize_or_zero();
        let v = self.vec();
        let proj = u * v.dot(u);
        let twist = Self { x: proj.x, y: proj.y, z: proj.z, w: self.w };
        let twist = if twist.norm_sq() < 1e-16 {
            Self::IDENTITY
        } else {
            twist.normalize()
        };
        let swing = self.mul(twist.conjugate()).normalize();
        (swing, twist)
    }

    pub fn to_mat3(self) -> Mat3 {
        let q = self.normalize();
        let (x, y, z, w) = (q.x, q.y, q.z, q.w);
        let xx = x * x;
        let yy = y * y;
        let zz = z * z;
        let xy = x * y;
        let xz = x * z;
        let yz = y * z;
        let wx = w * x;
        let wy = w * y;
        let wz = w * z;

        Mat3::from_cols(
            Vec3::new(1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz), 2.0 * (xz - wy)),
            Vec3::new(2.0 * (xy - wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx)),
            Vec3::new(2.0 * (xz + wy), 2.0 * (yz - wx), 1.0 - 2.0 * (xx + yy)),
        )
    }

    /// Convert proper orthonormal rotation matrix (det = +1) to unit quaternion (Shepperd's method).
    pub fn from_mat3(m: &Mat3) -> Self {
        let m00 = m.get(0, 0);
        let m11 = m.get(1, 1);
        let m22 = m.get(2, 2);
        let trace = m00 + m11 + m22;
        let q = if trace > 0.0 {
            let s = (trace + 1.0).sqrt() * 2.0;
            Self {
                w: 0.25 * s,
                x: (m.get(2, 1) - m.get(1, 2)) / s,
                y: (m.get(0, 2) - m.get(2, 0)) / s,
                z: (m.get(1, 0) - m.get(0, 1)) / s,
            }
        } else if m00 > m11 && m00 > m22 {
            let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
            Self {
                w: (m.get(2, 1) - m.get(1, 2)) / s,
                x: 0.25 * s,
                y: (m.get(0, 1) + m.get(1, 0)) / s,
                z: (m.get(0, 2) + m.get(2, 0)) / s,
            }
        } else if m11 > m22 {
            let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
            Self {
                w: (m.get(0, 2) - m.get(2, 0)) / s,
                x: (m.get(0, 1) + m.get(1, 0)) / s,
                y: 0.25 * s,
                z: (m.get(1, 2) + m.get(2, 1)) / s,
            }
        } else {
            let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
            Self {
                w: (m.get(1, 0) - m.get(0, 1)) / s,
                x: (m.get(0, 2) + m.get(2, 0)) / s,
                y: (m.get(1, 2) + m.get(2, 1)) / s,
                z: 0.25 * s,
            }
        };
        let q = q.normalize();
        if q.w < 0.0 { q.neg_sign() } else { q }
    }
}

/// Column-major 3x3 matrix.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Mat3 {
    pub cols: [Vec3; 3],
}

impl Default for Mat3 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Mat3 {
    pub const ZERO: Self = Self { cols: [Vec3::ZERO, Vec3::ZERO, Vec3::ZERO] };
    pub const IDENTITY: Self = Self { cols: [Vec3::X, Vec3::Y, Vec3::Z] };

    #[inline]
    pub const fn from_cols(c0: Vec3, c1: Vec3, c2: Vec3) -> Self {
        Self { cols: [c0, c1, c2] }
    }

    pub const fn from_rows(r0: Vec3, r1: Vec3, r2: Vec3) -> Self {
        Self {
            cols: [
                Vec3::new(r0.x, r1.x, r2.x),
                Vec3::new(r0.y, r1.y, r2.y),
                Vec3::new(r0.z, r1.z, r2.z),
            ],
        }
    }

    pub const fn from_diagonal(d: Vec3) -> Self {
        Self {
            cols: [
                Vec3::new(d.x, 0.0, 0.0),
                Vec3::new(0.0, d.y, 0.0),
                Vec3::new(0.0, 0.0, d.z),
            ],
        }
    }

    #[inline]
    pub fn get(&self, r: usize, c: usize) -> f64 {
        match r {
            0 => self.cols[c].x,
            1 => self.cols[c].y,
            2 => self.cols[c].z,
            _ => unreachable!(),
        }
    }

    #[inline]
    pub fn set(&mut self, r: usize, c: usize, v: f64) {
        match r {
            0 => self.cols[c].x = v,
            1 => self.cols[c].y = v,
            2 => self.cols[c].z = v,
            _ => unreachable!(),
        }
    }

    #[inline]
    pub fn trace(&self) -> f64 {
        self.cols[0].x + self.cols[1].y + self.cols[2].z
    }

    #[inline]
    pub fn det(&self) -> f64 {
        self.cols[0].dot(self.cols[1].cross(self.cols[2]))
    }

    pub fn transpose(&self) -> Self {
        Self::from_rows(self.cols[0], self.cols[1], self.cols[2])
    }

    #[inline]
    pub fn mul_vec3(&self, v: Vec3) -> Vec3 {
        self.cols[0] * v.x + self.cols[1] * v.y + self.cols[2] * v.z
    }

    pub fn mul_mat3(&self, rhs: &Self) -> Self {
        Self::from_cols(
            self.mul_vec3(rhs.cols[0]),
            self.mul_vec3(rhs.cols[1]),
            self.mul_vec3(rhs.cols[2]),
        )
    }

    pub fn add(&self, rhs: &Self) -> Self {
        Self::from_cols(
            self.cols[0] + rhs.cols[0],
            self.cols[1] + rhs.cols[1],
            self.cols[2] + rhs.cols[2],
        )
    }

    pub fn sub(&self, rhs: &Self) -> Self {
        Self::from_cols(
            self.cols[0] - rhs.cols[0],
            self.cols[1] - rhs.cols[1],
            self.cols[2] - rhs.cols[2],
        )
    }

    pub fn scale(&self, s: f64) -> Self {
        Self::from_cols(self.cols[0] * s, self.cols[1] * s, self.cols[2] * s)
    }

    pub fn outer_product(a: Vec3, b: Vec3) -> Self {
        Self::from_cols(a * b.x, a * b.y, a * b.z)
    }

    /// 3x3 cyclic Jacobi eigendecomposition for symmetric matrices:
    /// returns `(eigenvalues, R)` where `R * diag(eigenvalues) * R^T == self` and `det(R) == +1`.
    pub fn jacobi_eigen_symmetric(&self, sweeps: usize) -> (Vec3, Mat3) {
        let mut a = [[0.0f64; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                a[r][c] = 0.5 * (self.get(r, c) + self.get(c, r));
            }
        }
        let mut v = [[0.0f64; 3]; 3];
        v[0][0] = 1.0;
        v[1][1] = 1.0;
        v[2][2] = 1.0;

        let pairs = [(0, 1), (0, 2), (1, 2)];
        for _ in 0..sweeps.max(1) {
            let mut max_off = 0.0f64;
            for &(p, q) in &pairs {
                let apq = a[p][q];
                max_off = max_off.max(apq.abs());
                if apq.abs() < 1e-15 {
                    continue;
                }
                let app = a[p][p];
                let aqq = a[q][q];
                let tau = (aqq - app) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;

                a[p][p] = app - t * apq;
                a[q][q] = aqq + t * apq;
                a[p][q] = 0.0;
                a[q][p] = 0.0;

                for k in 0..3 {
                    if k != p && k != q {
                        let akp = a[k][p];
                        let akq = a[k][q];
                        a[k][p] = c * akp - s * akq;
                        a[p][k] = a[k][p];
                        a[k][q] = s * akp + c * akq;
                        a[q][k] = a[k][q];
                    }
                }
                for k in 0..3 {
                    let vkp = v[k][p];
                    let vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
            if max_off < 1e-14 {
                break;
            }
        }

        let mut r = Mat3::from_cols(
            Vec3::new(v[0][0], v[1][0], v[2][0]).normalize_or_zero(),
            Vec3::new(v[0][1], v[1][1], v[2][1]).normalize_or_zero(),
            Vec3::new(v[0][2], v[1][2], v[2][2]).normalize_or_zero(),
        );
        if r.det() < 0.0 {
            r.cols[2] = -r.cols[2];
        }
        (Vec3::new(a[0][0], a[1][1], a[2][2]), r)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Transform {
    pub pos: Vec3,
    pub rot: Quat,
    pub scale: Vec3,
}

impl Default for Transform {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Transform {
    pub const IDENTITY: Self = Self {
        pos: Vec3::ZERO,
        rot: Quat::IDENTITY,
        scale: Vec3::ONE,
    };

    #[inline]
    pub const fn from_pos(pos: Vec3) -> Self {
        Self { pos, rot: Quat::IDENTITY, scale: Vec3::ONE }
    }

    #[inline]
    pub const fn from_pos_rot(pos: Vec3, rot: Quat) -> Self {
        Self { pos, rot, scale: Vec3::ONE }
    }

    #[inline]
    pub fn transform_point(&self, p: Vec3) -> Vec3 {
        self.pos + self.rot.rotate_vec3(p.comp_mul(self.scale))
    }

    #[inline]
    pub fn transform_dir(&self, d: Vec3) -> Vec3 {
        self.rot.rotate_vec3(d)
    }

    #[inline]
    pub fn compose(&self, child: &Self) -> Self {
        Self {
            pos: self.transform_point(child.pos),
            rot: self.rot.mul(child.rot).normalize(),
            scale: self.scale.comp_mul(child.scale),
        }
    }

    /// Rigid inverse (assuming uniform non-zero scale; exact for rigid scale = 1).
    pub fn inverse_rigid(&self) -> Self {
        let inv_rot = self.rot.conjugate();
        let inv_scale = Vec3::new(
            if self.scale.x.abs() > 1e-12 { 1.0 / self.scale.x } else { 1.0 },
            if self.scale.y.abs() > 1e-12 { 1.0 / self.scale.y } else { 1.0 },
            if self.scale.z.abs() > 1e-12 { 1.0 / self.scale.z } else { 1.0 },
        );
        let inv_pos = inv_rot.rotate_vec3(-self.pos).comp_mul(inv_scale);
        Self { pos: inv_pos, rot: inv_rot, scale: inv_scale }
    }

    pub fn lerp_slerp(&self, other: &Self, t: f64) -> Self {
        Self {
            pos: self.pos.lerp(other.pos, t),
            rot: self.rot.slerp(other.rot, t),
            scale: self.scale.lerp(other.scale, t),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    pub const EMPTY: Self = Self {
        min: Vec3::splat(f64::INFINITY),
        max: Vec3::splat(f64::NEG_INFINITY),
    };

    #[inline]
    pub fn from_point(p: Vec3) -> Self {
        Self { min: p, max: p }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    #[inline]
    pub fn expand_point(&mut self, p: Vec3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    #[inline]
    pub fn union(&self, other: &Self) -> Self {
        if self.is_empty() {
            return *other;
        }
        if other.is_empty() {
            return *self;
        }
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    #[inline]
    pub fn expand_scalar(&self, margin: f64) -> Self {
        let m = Vec3::splat(margin);
        Self { min: self.min - m, max: self.max + m }
    }

    #[inline]
    pub fn intersects(&self, other: &Self) -> bool {
        self.min.x <= other.max.x
            && self.max.x >= other.min.x
            && self.min.y <= other.max.y
            && self.max.y >= other.min.y
            && self.min.z <= other.max.z
            && self.max.z >= other.min.z
    }

    #[inline]
    pub fn distance_sq_to_aabb(&self, other: &Self) -> f64 {
        let dx = if self.max.x < other.min.x {
            other.min.x - self.max.x
        } else if other.max.x < self.min.x {
            self.min.x - other.max.x
        } else {
            0.0
        };
        let dy = if self.max.y < other.min.y {
            other.min.y - self.max.y
        } else if other.max.y < self.min.y {
            self.min.y - other.max.y
        } else {
            0.0
        };
        let dz = if self.max.z < other.min.z {
            other.min.z - self.max.z
        } else if other.max.z < self.min.z {
            self.min.z - other.max.z
        } else {
            0.0
        };
        dx * dx + dy * dy + dz * dz
    }

    #[inline]
    pub fn center(&self) -> Vec3 {
        (self.min + self.max) * 0.5
    }

    #[inline]
    pub fn extents(&self) -> Vec3 {
        if self.is_empty() { Vec3::ZERO } else { self.max - self.min }
    }

    #[inline]
    pub fn diagonal(&self) -> f64 {
        self.extents().length()
    }

    pub fn transformed(&self, tf: &Transform) -> Self {
        if self.is_empty() {
            return Self::EMPTY;
        }
        let xs = [self.min.x, self.max.x];
        let ys = [self.min.y, self.max.y];
        let zs = [self.min.z, self.max.z];
        let mut out = Self::EMPTY;
        for &x in &xs {
            for &y in &ys {
                for &z in &zs {
                    out.expand_point(tf.transform_point(Vec3::new(x, y, z)));
                }
            }
        }
        out
    }
}

/// Row-major dense matrix for Jacobian IK, thin SVD, and null-space projections.
#[derive(Debug, Clone)]
pub struct DMat {
    pub rows: usize,
    pub cols: usize,
    pub data: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct ThinSvd {
    /// Left singular vectors: `m x r`
    pub u: DMat,
    /// Singular values (non-negative, descending): length `r = min(m, n)`
    pub s: Vec<f64>,
    /// Right singular vectors: `n x r`
    pub v: DMat,
}

impl DMat {
    pub fn zeros(rows: usize, cols: usize) -> Self {
        Self { rows, cols, data: vec![0.0; rows * cols] }
    }

    pub fn identity(n: usize) -> Self {
        let mut m = Self::zeros(n, n);
        for i in 0..n {
            m.set(i, i, 1.0);
        }
        m
    }

    #[inline]
    pub fn get(&self, r: usize, c: usize) -> f64 {
        self.data[r * self.cols + c]
    }

    #[inline]
    pub fn set(&mut self, r: usize, c: usize, val: f64) {
        self.data[r * self.cols + c] = val;
    }

    pub fn transpose(&self) -> Self {
        let mut out = Self::zeros(self.cols, self.rows);
        for r in 0..self.rows {
            for c in 0..self.cols {
                out.set(c, r, self.get(r, c));
            }
        }
        out
    }

    pub fn mul(&self, rhs: &Self) -> Self {
        assert_eq!(self.cols, rhs.rows);
        let mut out = Self::zeros(self.rows, rhs.cols);
        for i in 0..self.rows {
            for k in 0..self.cols {
                let aik = self.get(i, k);
                if aik == 0.0 {
                    continue;
                }
                for j in 0..rhs.cols {
                    let cur = out.get(i, j);
                    out.set(i, j, cur + aik * rhs.get(k, j));
                }
            }
        }
        out
    }

    pub fn mul_vec(&self, x: &[f64]) -> Vec<f64> {
        assert_eq!(self.cols, x.len());
        let mut out = vec![0.0; self.rows];
        for i in 0..self.rows {
            let mut sum = 0.0;
            for j in 0..self.cols {
                sum += self.get(i, j) * x[j];
            }
            out[i] = sum;
        }
        out
    }

    pub fn sub(&self, rhs: &Self) -> Self {
        assert_eq!(self.rows, rhs.rows);
        assert_eq!(self.cols, rhs.cols);
        let data = self.data.iter().zip(&rhs.data).map(|(a, b)| a - b).collect();
        Self { rows: self.rows, cols: self.cols, data }
    }

    /// Thin SVD via one-sided Jacobi rotations (handles both `m >= n` and `m < n`).
    pub fn svd_thin(&self) -> ThinSvd {
        if self.rows == 0 || self.cols == 0 {
            return ThinSvd {
                u: DMat::zeros(self.rows, 0),
                s: Vec::new(),
                v: DMat::zeros(self.cols, 0),
            };
        }
        if self.rows < self.cols {
            let t = self.transpose();
            let svd_t = t.svd_thin_tall();
            return ThinSvd { u: svd_t.v, s: svd_t.s, v: svd_t.u };
        }
        self.svd_thin_tall()
    }

    fn svd_thin_tall(&self) -> ThinSvd {
        let m = self.rows;
        let n = self.cols;
        assert!(m >= n);

        let mut u = self.clone(); // m x n
        let mut v = DMat::identity(n); // n x n

        let max_sweeps = 60;
        for _ in 0..max_sweeps {
            let mut converged = true;
            for p in 0..n {
                for q in (p + 1)..n {
                    let mut app = 0.0;
                    let mut aqq = 0.0;
                    let mut apq = 0.0;
                    for i in 0..m {
                        let up = u.get(i, p);
                        let uq = u.get(i, q);
                        app += up * up;
                        aqq += uq * uq;
                        apq += up * uq;
                    }
                    let denom = (app * aqq).sqrt();
                    if denom > 1e-18 && apq.abs() > 1e-13 * denom {
                        converged = false;
                        let tau = (aqq - app) / (2.0 * apq);
                        let t = if tau >= 0.0 {
                            1.0 / (tau + (1.0 + tau * tau).sqrt())
                        } else {
                            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                        };
                        let c = 1.0 / (1.0 + t * t).sqrt();
                        let s = t * c;

                        for i in 0..m {
                            let up = u.get(i, p);
                            let uq = u.get(i, q);
                            u.set(i, p, c * up - s * uq);
                            u.set(i, q, s * up + c * uq);
                        }
                        for i in 0..n {
                            let vp = v.get(i, p);
                            let vq = v.get(i, q);
                            v.set(i, p, c * vp - s * vq);
                            v.set(i, q, s * vp + c * vq);
                        }
                    }
                }
            }
            if converged {
                break;
            }
        }

        let mut s_vals = vec![0.0; n];
        for j in 0..n {
            let mut norm2 = 0.0;
            for i in 0..m {
                let x = u.get(i, j);
                norm2 += x * x;
            }
            let sigma = norm2.sqrt();
            s_vals[j] = sigma;
            if sigma > 1e-15 {
                let inv = 1.0 / sigma;
                for i in 0..m {
                    u.set(i, j, u.get(i, j) * inv);
                }
            } else {
                for i in 0..m {
                    u.set(i, j, 0.0);
                }
            }
        }

        // Sort singular triplets descending by sigma.
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by(|&a, &b| s_vals[b].total_cmp(&s_vals[a]));

        let mut u_sorted = DMat::zeros(m, n);
        let mut v_sorted = DMat::zeros(n, n);
        let mut s_sorted = vec![0.0; n];
        for (new_j, &old_j) in order.iter().enumerate() {
            s_sorted[new_j] = s_vals[old_j];
            for i in 0..m {
                u_sorted.set(i, new_j, u.get(i, old_j));
            }
            for i in 0..n {
                v_sorted.set(i, new_j, v.get(i, old_j));
            }
        }

        ThinSvd { u: u_sorted, s: s_sorted, v: v_sorted }
    }

    /// Damped pseudoinverse `J^# = V * diag(s / (s^2 + lambda^2)) * U^T` (size `n x m`).
    pub fn damped_pseudoinverse(&self, lambda: f64) -> DMat {
        let svd = self.svd_thin();
        let r = svd.s.len();
        let l2 = lambda * lambda;
        let mut scaled_v = DMat::zeros(self.cols, r);
        for k in 0..r {
            let s = svd.s[k];
            let factor = if s > 1e-12 || l2 > 0.0 { s / (s * s + l2) } else { 0.0 };
            for i in 0..self.cols {
                scaled_v.set(i, k, svd.v.get(i, k) * factor);
            }
        }
        scaled_v.mul(&svd.u.transpose())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quat_log_exp_roundtrip() {
        let q = Quat::from_axis_angle(Vec3::new(1.0, 2.0, -3.0), 1.7);
        let w = q.log_so3();
        let q2 = Quat::exp_so3(w);
        assert!(q.angle_between(q2) < 1e-12);
    }

    #[test]
    fn mat3_jacobi_reconstructs() {
        let m = Mat3::from_rows(
            Vec3::new(4.0, 1.2, -0.5),
            Vec3::new(1.2, 2.5, 0.8),
            Vec3::new(-0.5, 0.8, 3.1),
        );
        let (evals, r) = m.jacobi_eigen_symmetric(10);
        assert!((r.det() - 1.0).abs() < 1e-12);
        let recon = r.mul_mat3(&Mat3::from_diagonal(evals)).mul_mat3(&r.transpose());
        for i in 0..3 {
            for j in 0..3 {
                assert!((m.get(i, j) - recon.get(i, j)).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn thin_svd_reconstructs_wide_and_tall() {
        let mut a = DMat::zeros(3, 5);
        let vals = [
            1.0, 2.0, 0.0, -1.0, 0.5,
            0.0, 1.5, 3.0, 2.0, -0.5,
            -2.0, 0.5, 1.0, 0.0, 4.0,
        ];
        for (idx, &v) in vals.iter().enumerate() {
            a.data[idx] = v;
        }
        let svd = a.svd_thin();
        let mut s_mat = DMat::zeros(svd.s.len(), svd.s.len());
        for (i, &s) in svd.s.iter().enumerate() {
            s_mat.set(i, i, s);
        }
        let recon = svd.u.mul(&s_mat).mul(&svd.v.transpose());
        for i in 0..a.data.len() {
            assert!((a.data[i] - recon.data[i]).abs() < 1e-11);
        }
    }
}
