use crate::math::{Aabb, Transform, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    pub fn unit(self) -> Vec3 {
        match self {
            Axis::X => Vec3::X,
            Axis::Y => Vec3::Y,
            Axis::Z => Vec3::Z,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialPbr {
    pub name: String,
    pub base_color: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
}

impl Default for MaterialPbr {
    fn default() -> Self {
        Self {
            name: "default_alloy".to_string(),
            base_color: [0.68, 0.72, 0.78, 1.0],
            metallic: 0.35,
            roughness: 0.45,
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TriMesh {
    pub name: String,
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub indices: Vec<[u32; 3]>,
    pub material: MaterialPbr,
}

impl TriMesh {
    pub fn new(name: impl Into<String>, positions: Vec<Vec3>, indices: Vec<[u32; 3]>) -> Self {
        let mut mesh = Self {
            name: name.into(),
            positions,
            normals: Vec::new(),
            indices,
            material: MaterialPbr::default(),
        };
        mesh.recompute_normals();
        mesh
    }

    pub fn with_color(mut self, r: f32, g: f32, b: f32) -> Self {
        self.material.base_color = [r, g, b, 1.0];
        self
    }

    pub fn recompute_normals(&mut self) {
        let mut acc = vec![Vec3::ZERO; self.positions.len()];
        for &[i0, i1, i2] in &self.indices {
            let a = self.positions[i0 as usize];
            let b = self.positions[i1 as usize];
            let c = self.positions[i2 as usize];
            let fnrm = (b - a).cross(c - a);
            acc[i0 as usize] += fnrm;
            acc[i1 as usize] += fnrm;
            acc[i2 as usize] += fnrm;
        }
        self.normals = acc
            .into_iter()
            .map(|n| {
                let u = n.normalize_or_zero();
                if u.length_sq() < 0.5 { Vec3::Z } else { u }
            })
            .collect();
    }

    pub fn vertex_mean(&self) -> Vec3 {
        if self.positions.is_empty() {
            return Vec3::ZERO;
        }
        let mut sum = Vec3::ZERO;
        for &p in &self.positions {
            sum += p;
        }
        sum / (self.positions.len() as f64)
    }

    pub fn aabb(&self) -> Aabb {
        let mut bb = Aabb::EMPTY;
        for &p in &self.positions {
            bb.expand_point(p);
        }
        bb
    }

    /// Check edge-manifold watertightness: every directed half-edge (u, v) has an exact twin (v, u)
    /// and occurs once.
    pub fn is_watertight(&self) -> bool {
        if self.indices.is_empty() {
            return false;
        }
        let mut directed: HashMap<(u32, u32), u32> = HashMap::with_capacity(self.indices.len() * 3);
        for &[a, b, c] in &self.indices {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                if u == v {
                    return false;
                }
                let cnt = directed.entry((u, v)).or_insert(0);
                *cnt += 1;
                if *cnt > 1 {
                    return false;
                }
            }
        }
        for &(u, v) in directed.keys() {
            if !directed.contains_key(&(v, u)) {
                return false;
            }
        }
        true
    }

    pub fn transformed(&self, tf: &Transform) -> Self {
        let positions = self.positions.iter().map(|&p| tf.transform_point(p)).collect();
        let normals = self
            .normals
            .iter()
            .map(|&n| tf.transform_dir(n).normalize_or_zero())
            .collect();
        Self {
            name: self.name.clone(),
            positions,
            normals,
            indices: self.indices.clone(),
            material: self.material.clone(),
        }
    }

    /// Watertight box centered at origin with dimensions `(sx, sy, sz)`.
    pub fn make_box(name: impl Into<String>, sx: f64, sy: f64, sz: f64) -> Self {
        let hx = 0.5 * sx;
        let hy = 0.5 * sy;
        let hz = 0.5 * sz;
        let positions = vec![
            Vec3::new(-hx, -hy, -hz), // 0
            Vec3::new(hx, -hy, -hz),  // 1
            Vec3::new(hx, hy, -hz),   // 2
            Vec3::new(-hx, hy, -hz),  // 3
            Vec3::new(-hx, -hy, hz),  // 4
            Vec3::new(hx, -hy, hz),   // 5
            Vec3::new(hx, hy, hz),    // 6
            Vec3::new(-hx, hy, hz),   // 7
        ];
        // Outward CCW winding
        let indices = vec![
            // -Z bottom
            [0, 3, 2],
            [0, 2, 1],
            // +Z top
            [4, 5, 6],
            [4, 6, 7],
            // -Y front
            [0, 1, 5],
            [0, 5, 4],
            // +Y back
            [2, 3, 7],
            [2, 7, 6],
            // -X left
            [3, 0, 4],
            [3, 4, 7],
            // +X right
            [1, 2, 6],
            [1, 6, 5],
        ];
        Self::new(name, positions, indices)
    }

    /// Watertight cylinder centered at origin along `axis`.
    pub fn make_cylinder(
        name: impl Into<String>,
        radius: f64,
        height: f64,
        segs: usize,
        axis: Axis,
    ) -> Self {
        let segs = segs.max(6);
        let hh = 0.5 * height;
        let mut positions = Vec::with_capacity(2 * segs + 2);
        let map_pt = |x: f64, y: f64, z: f64| match axis {
            Axis::Z => Vec3::new(x, y, z),
            Axis::X => Vec3::new(z, x, y),
            Axis::Y => Vec3::new(y, z, x),
        };
        let bot_center = 0u32;
        positions.push(map_pt(0.0, 0.0, -hh));
        let top_center = 1u32;
        positions.push(map_pt(0.0, 0.0, hh));

        let bot_start = 2u32;
        for i in 0..segs {
            let ang = 2.0 * PI * (i as f64) / (segs as f64);
            let (s, c) = ang.sin_cos();
            positions.push(map_pt(radius * c, radius * s, -hh));
        }
        let top_start = bot_start + segs as u32;
        for i in 0..segs {
            let ang = 2.0 * PI * (i as f64) / (segs as f64);
            let (s, c) = ang.sin_cos();
            positions.push(map_pt(radius * c, radius * s, hh));
        }

        let mut indices = Vec::with_capacity(segs * 4);
        for i in 0..segs {
            let next = (i + 1) % segs;
            let b0 = bot_start + i as u32;
            let b1 = bot_start + next as u32;
            let t0 = top_start + i as u32;
            let t1 = top_start + next as u32;
            // bottom cap (-Z)
            indices.push([bot_center, b1, b0]);
            // top cap (+Z)
            indices.push([top_center, t0, t1]);
            // side quad
            indices.push([b0, b1, t1]);
            indices.push([b0, t1, t0]);
        }
        Self::new(name, positions, indices)
    }

    /// Watertight extruded spur gear centered at origin with spin axis along +Z.
    pub fn make_gear(name: impl Into<String>, teeth: usize, module: f64, thickness: f64) -> Self {
        let teeth = teeth.max(6);
        let pitch_r = 0.5 * (teeth as f64) * module;
        let outer_r = pitch_r + 1.0 * module;
        let root_r = (pitch_r - 1.25 * module).max(0.2 * pitch_r);
        let hh = 0.5 * thickness;

        // 4 profile vertices per tooth: root_start, tip_start, tip_end, root_end
        let n_prof = teeth * 4;
        let mut ring = Vec::with_capacity(n_prof);
        for t in 0..teeth {
            let base = 2.0 * PI * (t as f64) / (teeth as f64);
            let step = 2.0 * PI / (teeth as f64);
            let pts = [
                (base + 0.00 * step, root_r),
                (base + 0.18 * step, outer_r),
                (base + 0.42 * step, outer_r),
                (base + 0.60 * step, root_r),
            ];
            for (ang, r) in pts {
                ring.push((r * ang.cos(), r * ang.sin()));
            }
        }

        let mut positions = Vec::with_capacity(2 * n_prof + 2);
        let bot_c = 0u32;
        positions.push(Vec3::new(0.0, 0.0, -hh));
        let top_c = 1u32;
        positions.push(Vec3::new(0.0, 0.0, hh));

        let bot_start = 2u32;
        for &(x, y) in &ring {
            positions.push(Vec3::new(x, y, -hh));
        }
        let top_start = bot_start + n_prof as u32;
        for &(x, y) in &ring {
            positions.push(Vec3::new(x, y, hh));
        }

        let mut indices = Vec::with_capacity(n_prof * 4);
        for i in 0..n_prof {
            let next = (i + 1) % n_prof;
            let b0 = bot_start + i as u32;
            let b1 = bot_start + next as u32;
            let t0 = top_start + i as u32;
            let t1 = top_start + next as u32;
            indices.push([bot_c, b1, b0]);
            indices.push([top_c, t0, t1]);
            indices.push([b0, b1, t1]);
            indices.push([b0, t1, t0]);
        }
        Self::new(name, positions, indices)
    }

    /// Watertight capsule (hemisphere caps + cylinder body) centered at origin along `axis`.
    /// `length` is the cylindrical mid-section length (total height = `length + 2 * radius`).
    pub fn make_capsule(
        name: impl Into<String>,
        radius: f64,
        length: f64,
        segs: usize,
        hemi_rings: usize,
        axis: Axis,
    ) -> Self {
        let segs = segs.max(8);
        let hemi_rings = hemi_rings.max(3);
        let half_len = 0.5 * length.max(0.0);
        let map_pt = |x: f64, y: f64, z: f64| match axis {
            Axis::Z => Vec3::new(x, y, z),
            Axis::X => Vec3::new(z, x, y),
            Axis::Y => Vec3::new(y, z, x),
        };

        let mut positions = Vec::new();
        // Bottom pole
        let bot_pole = 0u32;
        positions.push(map_pt(0.0, 0.0, -(half_len + radius)));

        // Ring latitudes from bottom hemisphere -> top hemisphere
        let mut ring_starts = Vec::new();
        // Bottom hemisphere rings: k = 1..=hemi_rings (k == hemi_rings is bottom equator)
        for k in 1..=hemi_rings {
            let phi = -0.5 * PI + 0.5 * PI * (k as f64) / (hemi_rings as f64);
            let r_ring = radius * phi.cos();
            let z = -half_len + radius * phi.sin();
            ring_starts.push(positions.len() as u32);
            for s in 0..segs {
                let th = 2.0 * PI * (s as f64) / (segs as f64);
                positions.push(map_pt(r_ring * th.cos(), r_ring * th.sin(), z));
            }
        }
        // Extra intermediate cylinder rings for smooth skinning deformation along the limb
        let body_rings = 4usize;
        for b in 1..body_rings {
            let frac = (b as f64) / (body_rings as f64);
            let z = -half_len + 2.0 * half_len * frac;
            ring_starts.push(positions.len() as u32);
            for s in 0..segs {
                let th = 2.0 * PI * (s as f64) / (segs as f64);
                positions.push(map_pt(radius * th.cos(), radius * th.sin(), z));
            }
        }
        // Top hemisphere rings: k = 0..hemi_rings (k == 0 is top equator)
        for k in 0..hemi_rings {
            let phi = 0.5 * PI * (k as f64) / (hemi_rings as f64);
            let r_ring = radius * phi.cos();
            let z = half_len + radius * phi.sin();
            ring_starts.push(positions.len() as u32);
            for s in 0..segs {
                let th = 2.0 * PI * (s as f64) / (segs as f64);
                positions.push(map_pt(r_ring * th.cos(), r_ring * th.sin(), z));
            }
        }
        let top_pole = positions.len() as u32;
        positions.push(map_pt(0.0, 0.0, half_len + radius));

        let mut indices = Vec::new();
        // Bottom pole fan
        let first_ring = ring_starts[0];
        for s in 0..segs {
            let next = (s + 1) % segs;
            indices.push([bot_pole, first_ring + next as u32, first_ring + s as u32]);
        }
        // Ring-to-ring quads
        for r in 0..(ring_starts.len() - 1) {
            let a0 = ring_starts[r];
            let b0 = ring_starts[r + 1];
            for s in 0..segs {
                let next = (s + 1) % segs;
                let i00 = a0 + s as u32;
                let i01 = a0 + next as u32;
                let i10 = b0 + s as u32;
                let i11 = b0 + next as u32;
                indices.push([i00, i01, i11]);
                indices.push([i00, i11, i10]);
            }
        }
        // Top pole fan
        let last_ring = *ring_starts.last().unwrap();
        for s in 0..segs {
            let next = (s + 1) % segs;
            indices.push([top_pole, last_ring + s as u32, last_ring + next as u32]);
        }
        Self::new(name, positions, indices)
    }

    /// Merge multiple meshes into a single combined multi-shell mesh (ideal for testing GVB's
    /// robustness on multi-component / overlapping character shells!).
    pub fn merge_all(name: impl Into<String>, meshes: &[TriMesh]) -> Self {
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        let mut mat = MaterialPbr::default();
        if let Some(first) = meshes.first() {
            mat = first.material.clone();
        }
        for m in meshes {
            let base = positions.len() as u32;
            positions.extend_from_slice(&m.positions);
            for &[a, b, c] in &m.indices {
                indices.push([base + a, base + b, base + c]);
            }
        }
        let mut out = Self::new(name, positions, indices);
        out.material = mat;
        out
    }

    /// Build a clean articulated biped proxy mesh (~1.72 m tall, standing on Z=0, facing +X)
    /// composed of overlapping anatomical capsules for standalone organic rigging & locomotion demos.
    pub fn make_biped_proxy(name: impl Into<String>) -> Self {
        let mut parts = Vec::new();
        let add_seg = |parts: &mut Vec<TriMesh>, p0: Vec3, p1: Vec3, r: f64| {
            let d = p1 - p0;
            let len = d.length();
            let mid = (p0 + p1) * 0.5;
            let rot = bonedry_rot_from_z(d.normalize_or_zero());
            let cap = TriMesh::make_capsule("seg", r, (len - 0.5 * r).max(0.02), 12, 3, Axis::Z)
                .transformed(&Transform::from_pos_rot(mid, rot));
            parts.push(cap);
        };

        // Pelvis, torso, chest, head (Z-up, facing +X, Y is left/right)
        add_seg(&mut parts, Vec3::new(0.0, 0.0, 0.88), Vec3::new(0.0, 0.0, 1.12), 0.13);
        add_seg(&mut parts, Vec3::new(0.0, 0.0, 1.12), Vec3::new(0.0, 0.0, 1.44), 0.15);
        add_seg(&mut parts, Vec3::new(0.0, 0.0, 1.50), Vec3::new(0.0, 0.0, 1.66), 0.10);
        // Left & Right legs (Y = +0.11 left, -0.11 right)
        for &sy in &[0.11, -0.11] {
            add_seg(&mut parts, Vec3::new(0.0, sy, 0.88), Vec3::new(0.0, sy, 0.46), 0.075);
            add_seg(&mut parts, Vec3::new(0.0, sy, 0.46), Vec3::new(0.0, sy, 0.05), 0.055);
            add_seg(&mut parts, Vec3::new(-0.02, sy, 0.04), Vec3::new(0.11, sy, 0.04), 0.042);
        }
        // Left & Right arms in clean A-pose (~35 deg outward) for crisp voxel separation at bind time
        for &s_sign in &[1.0f64, -1.0f64] {
            let sh = Vec3::new(0.0, s_sign * 0.21, 1.38);
            let el = Vec3::new(0.0, s_sign * 0.36, 1.13);
            let wr = Vec3::new(0.0, s_sign * 0.48, 0.90);
            add_seg(&mut parts, sh, el, 0.048);
            add_seg(&mut parts, el, wr, 0.038);
        }
        // Expressive tail behind pelvis (-X) for Rain World secondary chain demo
        add_seg(&mut parts, Vec3::new(-0.10, 0.0, 0.90), Vec3::new(-0.32, 0.0, 0.84), 0.036);
        add_seg(&mut parts, Vec3::new(-0.32, 0.0, 0.84), Vec3::new(-0.54, 0.0, 0.78), 0.026);

        let mut merged = Self::merge_all(name, &parts);
        merged.material = MaterialPbr {
            name: "character_clay".into(),
            base_color: [0.34, 0.62, 0.78, 1.0],
            metallic: 0.08,
            roughness: 0.62,
        };
        merged
    }
}

fn bonedry_rot_from_z(dir: Vec3) -> crate::math::Quat {
    if dir.length_sq() < 0.5 {
        crate::math::Quat::IDENTITY
    } else {
        crate::math::Quat::from_rotation_arc(Vec3::Z, dir)
    }
}
