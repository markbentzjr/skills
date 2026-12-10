use bonedry_core::{Transform, TriMesh, Vec3};

pub struct Camera {
    pub eye: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    pub forward: Vec3,
    pub fov_y_rad: f64,
    pub near: f64,
    pub aspect: f64,
}

impl Camera {
    pub fn look_at(eye: Vec3, target: Vec3, world_up: Vec3, fov_y_deg: f64, aspect: f64) -> Self {
        let forward = (target - eye).normalize_or_zero();
        let right = forward.cross(world_up).normalize_or_zero();
        let up = right.cross(forward).normalize_or_zero();
        Self {
            eye,
            right,
            up,
            forward,
            fov_y_rad: fov_y_deg.to_radians(),
            near: 0.01,
            aspect,
        }
    }

    /// Project world point `p` to `(screen_x, screen_y, depth)` inside tile `(w, h)`.
    pub fn project(&self, p: Vec3, w: usize, h: usize) -> Option<(f64, f64, f64)> {
        let rel = p - self.eye;
        let z = rel.dot(self.forward);
        if z <= self.near {
            return None;
        }
        let x = rel.dot(self.right);
        let y = rel.dot(self.up);
        let tan_half = (0.5 * self.fov_y_rad).tan();
        let ndc_x = x / (z * tan_half * self.aspect);
        let ndc_y = y / (z * tan_half);
        let sx = (ndc_x * 0.5 + 0.5) * (w as f64);
        let sy = (0.5 - ndc_y * 0.5) * (h as f64);
        Some((sx, sy, z))
    }
}

pub struct Framebuffer {
    pub w: usize,
    pub h: usize,
    pub color: Vec<[u8; 3]>,
    pub depth: Vec<f32>,
    pub obj_id: Vec<u16>,
}

impl Framebuffer {
    pub fn new(w: usize, h: usize) -> Self {
        Self::new_with_theme(w, h, false)
    }

    pub fn new_with_theme(w: usize, h: usize, dark: bool) -> Self {
        let mut color = vec![[238, 241, 246]; w * h];
        for y in 0..h {
            let t = (y as f32) / (h.max(1) as f32);
            let (r, g, b) = if dark {
                // Pure neutral monochrome dark studio gradient (#121215 -> #0B0B0D)
                let v = (18.0 - 7.0 * t) as u8;
                (v, v, v.saturating_add(2))
            } else {
                (
                    (244.0 - 18.0 * t) as u8,
                    (247.0 - 16.0 * t) as u8,
                    (252.0 - 12.0 * t) as u8,
                )
            };
            for x in 0..w {
                color[y * w + x] = [r, g, b];
            }
        }
        Self {
            w,
            h,
            color,
            depth: vec![f32::INFINITY; w * h],
            obj_id: vec![0; w * h],
        }
    }

    /// Exact s x s box-filter supersampled anti-aliasing downsample.
    pub fn downsample_box(&self, ssaa: usize) -> Vec<[u8; 3]> {
        if ssaa <= 1 {
            return self.color.clone();
        }
        let ow = self.w / ssaa;
        let oh = self.h / ssaa;
        let denom = (ssaa * ssaa) as u32;
        let half = denom / 2;
        let mut out = vec![[0u8; 3]; ow * oh];
        for oy in 0..oh {
            for ox in 0..ow {
                let mut sr = 0u32;
                let mut sg = 0u32;
                let mut sb = 0u32;
                for sy in 0..ssaa {
                    let row = (oy * ssaa + sy) * self.w + ox * ssaa;
                    for sx in 0..ssaa {
                        let px = self.color[row + sx];
                        sr += px[0] as u32;
                        sg += px[1] as u32;
                        sb += px[2] as u32;
                    }
                }
                out[oy * ow + ox] = [
                    ((sr + half) / denom) as u8,
                    ((sg + half) / denom) as u8,
                    ((sb + half) / denom) as u8,
                ];
            }
        }
        out
    }

    pub fn draw_mesh(
        &mut self,
        mesh: &TriMesh,
        tf: &Transform,
        cam: &Camera,
        obj_tag: u16,
        tint_red: bool,
    ) {
        let base_c = if tint_red {
            [0.92f64, 0.14, 0.14]
        } else {
            [
                mesh.material.base_color[0] as f64,
                mesh.material.base_color[1] as f64,
                mesh.material.base_color[2] as f64,
            ]
        };
        let rough = (mesh.material.roughness as f64).clamp(0.15, 0.95);
        let metal = (mesh.material.metallic as f64).clamp(0.0, 1.0);
        let spec_pow = 8.0 + (1.0 - rough) * 44.0;
        let spec_amp = (1.0 - rough) * (0.24 + 0.30 * metal);

        let key_dir = Vec3::new(0.45, -0.55, 0.70).normalize_or_zero();
        let fill_dir = Vec3::new(-0.60, 0.50, 0.35).normalize_or_zero();

        for &[i0, i1, i2] in &mesh.indices {
            let p0 = tf.transform_point(mesh.positions[i0 as usize]);
            let p1 = tf.transform_point(mesh.positions[i1 as usize]);
            let p2 = tf.transform_point(mesh.positions[i2 as usize]);

            let n = (p1 - p0).cross(p2 - p0).normalize_or_zero();
            if n.length_sq() < 0.5 {
                continue;
            }
            let view_dir = (cam.eye - (p0 + p1 + p2) * (1.0 / 3.0)).normalize_or_zero();
            let ndotv = n.dot(view_dir);
            if ndotv < -0.05 {
                continue;
            }
            let n_shade = if ndotv < 0.0 { -n } else { n };

            let (Some(s0), Some(s1), Some(s2)) = (
                cam.project(p0, self.w, self.h),
                cam.project(p1, self.w, self.h),
                cam.project(p2, self.w, self.h),
            ) else {
                continue;
            };

            // 3-point studio lighting + Blinn-Phong specular highlight + Fresnel rim
            let hemi = 0.30 + 0.16 * (0.5 * (n_shade.z + 1.0));
            let key = n_shade.dot(key_dir).max(0.0) * 0.62;
            let fill = n_shade.dot(fill_dir).max(0.0) * 0.22;
            let rim = (1.0 - n_shade.dot(view_dir).abs()).powi(2) * 0.16;
            let half_v = (key_dir + view_dir).normalize_or_zero();
            let spec = n_shade.dot(half_v).max(0.0).powf(spec_pow) * spec_amp;
            let lit = (hemi + key + fill + rim).clamp(0.0, 1.35);

            // Metallic specular tints with base color; dielectric specular is neutral white
            let sr = spec * (1.0 - metal + metal * base_c[0]);
            let sg = spec * (1.0 - metal + metal * base_c[1]);
            let sb = spec * (1.0 - metal + metal * base_c[2]);

            let rgb = [
                ((base_c[0] * lit + sr) * 255.0).clamp(0.0, 255.0) as u8,
                ((base_c[1] * lit + sg) * 255.0).clamp(0.0, 255.0) as u8,
                ((base_c[2] * lit + sb) * 255.0).clamp(0.0, 255.0) as u8,
            ];

            self.raster_tri(s0, s1, s2, rgb, obj_tag);
        }
    }

    fn raster_tri(
        &mut self,
        v0: (f64, f64, f64),
        v1: (f64, f64, f64),
        v2: (f64, f64, f64),
        rgb: [u8; 3],
        obj_tag: u16,
    ) {
        let min_x = v0.0.min(v1.0).min(v2.0).floor().max(0.0) as usize;
        let max_x = v0.0.max(v1.0).max(v2.0).ceil().min((self.w - 1) as f64) as usize;
        let min_y = v0.1.min(v1.1).min(v2.1).floor().max(0.0) as usize;
        let max_y = v0.1.max(v1.1).max(v2.1).ceil().min((self.h - 1) as f64) as usize;
        if min_x > max_x || min_y > max_y {
            return;
        }

        let area = edge_fn(v0.0, v0.1, v1.0, v1.1, v2.0, v2.1);
        if area.abs() < 1e-6 {
            return;
        }
        let inv_area = 1.0 / area;

        for y in min_y..=max_y {
            let py = y as f64 + 0.5;
            for x in min_x..=max_x {
                let px = x as f64 + 0.5;
                let w0 = edge_fn(v1.0, v1.1, v2.0, v2.1, px, py) * inv_area;
                let w1 = edge_fn(v2.0, v2.1, v0.0, v0.1, px, py) * inv_area;
                let w2 = edge_fn(v0.0, v0.1, v1.0, v1.1, px, py) * inv_area;
                if w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6 {
                    let z = (w0 * v0.2 + w1 * v1.2 + w2 * v2.2) as f32;
                    let idx = y * self.w + x;
                    if z < self.depth[idx] {
                        self.depth[idx] = z;
                        self.color[idx] = rgb;
                        self.obj_id[idx] = obj_tag;
                    }
                }
            }
        }
    }

    /// Crisp silhouette outlines along object-id and depth discontinuities.
    pub fn apply_silhouettes(&mut self) {
        let orig_id = self.obj_id.clone();
        let orig_d = self.depth.clone();
        for y in 1..(self.h.saturating_sub(1)) {
            for x in 1..(self.w.saturating_sub(1)) {
                let idx = y * self.w + x;
                let id = orig_id[idx];
                if id == 0 {
                    continue;
                }
                let d = orig_d[idx];
                let neighbors = [idx - 1, idx + 1, idx - self.w, idx + self.w];
                let is_edge = neighbors.iter().any(|&ni| {
                    orig_id[ni] != id || (orig_d[ni].is_finite() && (orig_d[ni] - d).abs() > 0.08 * d)
                });
                if is_edge {
                    let c = self.color[idx];
                    self.color[idx] = [(c[0] / 3), (c[1] / 3), (c[2] / 3)];
                }
            }
        }
    }

    pub fn draw_line_2d(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, rgb: [u8; 3]) {
        self.draw_thick_line_2d(x0, y0, x1, y1, 0, rgb);
    }

    pub fn draw_thick_line_2d(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, radius: i32, rgb: [u8; 3]) {
        let mut x0 = x0;
        let mut y0 = y0;
        let dx = (x1 - x0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let dy = -(y1 - y0).abs();
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        loop {
            if radius <= 0 {
                if x0 >= 0 && y0 >= 0 && (x0 as usize) < self.w && (y0 as usize) < self.h {
                    self.color[(y0 as usize) * self.w + (x0 as usize)] = rgb;
                }
            } else {
                self.draw_circle_2d(x0, y0, radius, rgb);
            }
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x0 += sx;
            }
            if e2 <= dx {
                err += dx;
                y0 += sy;
            }
        }
    }

    pub fn draw_circle_2d(&mut self, cx: i32, cy: i32, r: i32, rgb: [u8; 3]) {
        for dy in -r..=r {
            for dx in -r..=r {
                if dx * dx + dy * dy <= r * r {
                    let x = cx + dx;
                    let y = cy + dy;
                    if x >= 0 && y >= 0 && (x as usize) < self.w && (y as usize) < self.h {
                        self.color[(y as usize) * self.w + (x as usize)] = rgb;
                    }
                }
            }
        }
    }

    pub fn draw_text(&mut self, mut x: i32, y: i32, text: &str, rgb: [u8; 3]) {
        for ch in text.chars() {
            let glyph = glyph_5x7(ch);
            for (row, &bits) in glyph.iter().enumerate() {
                for col in 0..5 {
                    if (bits >> (4 - col)) & 1 != 0 {
                        let px = x + col as i32;
                        let py = y + row as i32;
                        if px >= 0 && py >= 0 && (px as usize) < self.w && (py as usize) < self.h {
                            self.color[(py as usize) * self.w + (px as usize)] = rgb;
                        }
                    }
                }
            }
            x += 6;
        }
    }
}

#[inline]
fn edge_fn(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> f64 {
    (cx - ax) * (by - ay) - (cy - ay) * (bx - ax)
}

fn glyph_5x7(c: char) -> [u8; 7] {
    match c.to_ascii_uppercase() {
        '0' => [0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110],
        '1' => [0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        '2' => [0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111],
        '3' => [0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110],
        '4' => [0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010],
        '5' => [0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110],
        '6' => [0b01110, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b01110],
        '7' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000],
        '8' => [0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110],
        '9' => [0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b11100],
        'F' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000],
        'S' => [0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110],
        'H' => [0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'I' => [0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        'T' => [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        '.' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100],
        ' ' => [0; 7],
        _ => [0b00000, 0b00000, 0b01110, 0b01110, 0b01110, 0b00000, 0b00000],
    }
}
