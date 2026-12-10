//! Zero-GPU pure-Rust 2D Orthographic Painter's-Order SSAA Rasterizer.

use bonedry_bind::deform_skinned_mesh_2d;
use bonedry_core::{Aabb2, Clip2D, LinkId, LintReport, Rig2D, Shape2D, Transform2D, Vec2};
use std::collections::HashSet;

/// Orthographic 2D camera mapping Y-up world meters into Y-down screen pixels.
#[derive(Debug, Clone, Copy)]
pub struct OrthoCamera2D {
    pub center: Vec2,
    pub scale_px_per_m: f64,
    pub w: usize,
    pub h: usize,
}

impl OrthoCamera2D {
    #[must_use]
    pub fn fit_aabb(bb: &Aabb2, w: usize, h: usize, padding_frac: f64) -> Self {
        let size = bb.size().max(Vec2::splat(0.15));
        let pad = 1.0 + 2.0 * padding_frac.max(0.05);
        let sx = (w as f64) / (size.x * pad);
        let sy = (h as f64) / (size.y * pad);
        Self {
            center: bb.center(),
            scale_px_per_m: sx.min(sy).max(1.0),
            w,
            h,
        }
    }

    #[inline]
    #[must_use]
    pub fn project(&self, p: Vec2) -> (f64, f64) {
        let sx = 0.5 * (self.w as f64) + (p.x - self.center.x) * self.scale_px_per_m;
        let sy = 0.5 * (self.h as f64) - (p.y - self.center.y) * self.scale_px_per_m;
        (sx, sy)
    }
}

/// Software RGBA8 2D Canvas with alpha compositing and SSAA downsampling.
pub struct Canvas2D {
    pub w: usize,
    pub h: usize,
    pub rgba: Vec<[u8; 4]>,
}

impl Canvas2D {
    #[must_use]
    pub fn new_transparent(w: usize, h: usize) -> Self {
        Self { w, h, rgba: vec![[0, 0, 0, 0]; w * h] }
    }

    #[must_use]
    pub fn new_studio(w: usize, h: usize, dark: bool) -> Self {
        let mut rgba = vec![[242, 245, 250, 255]; w * h];
        for y in 0..h {
            let t = (y as f32) / (h.max(1) as f32);
            let px = if dark {
                let v = (20.0 - 7.0 * t) as u8;
                [v, v, v.saturating_add(3), 255]
            } else {
                [
                    (246.0 - 14.0 * t) as u8,
                    (248.0 - 12.0 * t) as u8,
                    (252.0 - 10.0 * t) as u8,
                    255,
                ]
            };
            for x in 0..w {
                rgba[y * w + x] = px;
            }
        }
        Self { w, h, rgba }
    }

    #[inline]
    pub fn blend_pixel(&mut self, x: i32, y: i32, src: [u8; 4]) {
        if x < 0 || y < 0 || x >= self.w as i32 || y >= self.h as i32 || src[3] == 0 {
            return;
        }
        let idx = (y as usize) * self.w + (x as usize);
        if src[3] == 255 {
            self.rgba[idx] = src;
            return;
        }
        let dst = self.rgba[idx];
        let sa = (src[3] as u32) as f32 / 255.0;
        let da = (dst[3] as u32) as f32 / 255.0;
        let out_a = sa + da * (1.0 - sa);
        if out_a <= 1e-6 {
            self.rgba[idx] = [0, 0, 0, 0];
            return;
        }
        let blend_c = |sc: u8, dc: u8| -> u8 {
            let v = (sc as f32 * sa + dc as f32 * da * (1.0 - sa)) / out_a;
            v.round().clamp(0.0, 255.0) as u8
        };
        self.rgba[idx] = [
            blend_c(src[0], dst[0]),
            blend_c(src[1], dst[1]),
            blend_c(src[2], dst[2]),
            (out_a * 255.0).round().clamp(0.0, 255.0) as u8,
        ];
    }

    pub fn fill_triangle(&mut self, p0: (f64, f64), p1: (f64, f64), p2: (f64, f64), rgba: [u8; 4]) {
        let min_x = p0.0.min(p1.0).min(p2.0).floor().max(0.0) as i32;
        let max_x = p0.0.max(p1.0).max(p2.0).ceil().min((self.w as f64) - 1.0) as i32;
        let min_y = p0.1.min(p1.1).min(p2.1).floor().max(0.0) as i32;
        let max_y = p0.1.max(p1.1).max(p2.1).ceil().min((self.h as f64) - 1.0) as i32;
        if min_x > max_x || min_y > max_y {
            return;
        }

        let area = (p1.0 - p0.0) * (p2.1 - p0.1) - (p1.1 - p0.1) * (p2.0 - p0.0);
        if area.abs() < 1e-6 {
            return;
        }
        let sign = if area > 0.0 { 1.0 } else { -1.0 };

        for y in min_y..=max_y {
            let py = y as f64 + 0.5;
            for x in min_x..=max_x {
                let px = x as f64 + 0.5;
                let e0 = ((p1.0 - p0.0) * (py - p0.1) - (p1.1 - p0.1) * (px - p0.0)) * sign;
                let e1 = ((p2.0 - p1.0) * (py - p1.1) - (p2.1 - p1.1) * (px - p1.0)) * sign;
                let e2 = ((p0.0 - p2.0) * (py - p2.1) - (p0.1 - p2.1) * (px - p2.0)) * sign;
                if e0 >= -1e-4 && e1 >= -1e-4 && e2 >= -1e-4 {
                    self.blend_pixel(x, y, rgba);
                }
            }
        }
    }

    pub fn draw_circle(&mut self, cx: f64, cy: f64, r: f64, rgba: [u8; 4]) {
        let ir = r.ceil() as i32;
        let icx = cx.round() as i32;
        let icy = cy.round() as i32;
        let r2 = r * r;
        for dy in -ir..=ir {
            for dx in -ir..=ir {
                let fx = (icx + dx) as f64 + 0.5 - cx;
                let fy = (icy + dy) as f64 + 0.5 - cy;
                if fx * fx + fy * fy <= r2 {
                    self.blend_pixel(icx + dx, icy + dy, rgba);
                }
            }
        }
    }

    pub fn draw_segment(&mut self, p0: (f64, f64), p1: (f64, f64), radius: f64, rgba: [u8; 4]) {
        let r = radius.max(0.5);
        let dx = p1.0 - p0.0;
        let dy = p1.1 - p0.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-4 {
            self.draw_circle(p0.0, p0.1, r, rgba);
            return;
        }
        let steps = (len / (r * 0.5).max(0.5)).ceil() as usize;
        for i in 0..=steps {
            let t = (i as f64) / (steps.max(1) as f64);
            self.draw_circle(p0.0 + dx * t, p0.1 + dy * t, r, rgba);
        }
    }

    /// Draw a Spine/Godot-style tapered bone diamond from head `h` to tail `t`.
    pub fn draw_bone_wedge(&mut self, h: (f64, f64), t: (f64, f64), rgba: [u8; 4]) {
        let dx = t.0 - h.0;
        let dy = t.1 - h.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 2.0 {
            return;
        }
        let ux = dx / len;
        let uy = dy / len;
        let px = -uy;
        let py = ux;
        let mid_frac = 0.22;
        let w = (len * 0.09).clamp(2.0, 9.0);
        let mx = h.0 + dx * mid_frac;
        let my = h.1 + dy * mid_frac;
        let left = (mx + px * w, my + py * w);
        let right = (mx - px * w, my - py * w);
        self.fill_triangle(h, left, t, rgba);
        self.fill_triangle(h, t, right, rgba);
    }

    #[must_use]
    pub fn downsample_box_rgba(&self, ssaa: usize) -> Vec<u8> {
        let ss = ssaa.max(1);
        let ow = self.w / ss;
        let oh = self.h / ss;
        let denom = (ss * ss) as u32;
        let half = denom / 2;
        let mut out = vec![0u8; ow * oh * 4];
        for oy in 0..oh {
            for ox in 0..ow {
                let mut sr = 0u32;
                let mut sg = 0u32;
                let mut sb = 0u32;
                let mut sa = 0u32;
                for sy in 0..ss {
                    let row = (oy * ss + sy) * self.w + ox * ss;
                    for sx in 0..ss {
                        let px = self.rgba[row + sx];
                        sr += px[0] as u32;
                        sg += px[1] as u32;
                        sb += px[2] as u32;
                        sa += px[3] as u32;
                    }
                }
                let base = (oy * ow + ox) * 4;
                out[base] = ((sr + half) / denom) as u8;
                out[base + 1] = ((sg + half) / denom) as u8;
                out[base + 2] = ((sb + half) / denom) as u8;
                out[base + 3] = ((sa + half) / denom) as u8;
            }
        }
        out
    }

    #[must_use]
    pub fn downsample_box_rgb(&self, ssaa: usize) -> Vec<[u8; 3]> {
        let rgba = self.downsample_box_rgba(ssaa);
        rgba.chunks_exact(4).map(|c| [c[0], c[1], c[2]]).collect()
    }
}

fn color_f32_to_u8(c: [f32; 4]) -> [u8; 4] {
    [
        (c[0].clamp(0.0, 1.0) * 255.0).round() as u8,
        (c[1].clamp(0.0, 1.0) * 255.0).round() as u8,
        (c[2].clamp(0.0, 1.0) * 255.0).round() as u8,
        (c[3].clamp(0.0, 1.0) * 255.0).round() as u8,
    ]
}

/// Options controlling overlays rendered onto a 2D canvas.
#[derive(Debug, Clone, Copy)]
pub struct Frame2DRenderOpts {
    pub draw_grid: bool,
    pub draw_bones: bool,
    pub dark_theme: bool,
    pub ssaa: usize,
}

/// Sample world-space 2D cloth vertex arrays for every garment in `rig` at time `t`.
#[must_use]
pub fn sample_cloth_verts_2d(rig: &Rig2D, clip: Option<&Clip2D>, t: f64) -> Vec<Vec<Vec2>> {
    rig.cloths
        .iter()
        .map(|c| {
            clip.and_then(|cl| cl.sample_cloth_positions(&c.name, t))
                .unwrap_or_else(|| c.rest_positions.clone())
        })
        .collect()
}

/// Render a single pose of `rig` onto `canvas` in strict painter's `z_order`.
#[allow(clippy::too_many_arguments)]
pub fn render_rig_frame_2d(
    canvas: &mut Canvas2D,
    cam: &OrthoCamera2D,
    rig: &Rig2D,
    poses: &[Transform2D],
    cloth_verts: &[Vec<Vec2>],
    draw_order: &[LinkId],
    red_links: &HashSet<LinkId>,
    hit_points: &[Vec2],
    opts: Frame2DRenderOpts,
) {
    let ss = opts.ssaa.max(1) as f64;

    // 1. Optional ground plane & metric grid
    if opts.draw_grid {
        let grid_col = if opts.dark_theme {
            [42, 46, 54, 255]
        } else {
            [216, 222, 232, 255]
        };
        let half_w = 0.5 * (cam.w as f64) / cam.scale_px_per_m;
        let half_h = 0.5 * (cam.h as f64) / cam.scale_px_per_m;
        let step = if half_w > 3.0 { 1.0 } else if half_w > 0.8 { 0.25 } else { 0.1 };
        let x0 = ((cam.center.x - half_w) / step).floor() as i32;
        let x1 = ((cam.center.x + half_w) / step).ceil() as i32;
        let y0 = ((cam.center.y - half_h) / step).floor() as i32;
        let y1 = ((cam.center.y + half_h) / step).ceil() as i32;
        for gx in x0..=x1 {
            let wx = (gx as f64) * step;
            let p0 = cam.project(Vec2::new(wx, cam.center.y - half_h));
            let p1 = cam.project(Vec2::new(wx, cam.center.y + half_h));
            canvas.draw_segment(p0, p1, 0.5 * ss, grid_col);
        }
        for gy in y0..=y1 {
            let wy = (gy as f64) * step;
            let p0 = cam.project(Vec2::new(cam.center.x - half_w, wy));
            let p1 = cam.project(Vec2::new(cam.center.x + half_w, wy));
            canvas.draw_segment(p0, p1, 0.5 * ss, grid_col);
        }
        if let Some(gy) = rig.ground_y {
            let g_col = if opts.dark_theme {
                [110, 120, 138, 255]
            } else {
                [92, 102, 118, 255]
            };
            let p0 = cam.project(Vec2::new(cam.center.x - half_w, gy));
            let p1 = cam.project(Vec2::new(cam.center.x + half_w, gy));
            canvas.draw_segment(p0, p1, 1.3 * ss, g_col);
        }
    }

    // 2. Collect drawables (links + skinned meshes + 2D cloth garments) sorted by painter's z_order
    enum DrawItem {
        Link(LinkId),
        Skinned(usize),
        Cloth(usize),
        Equipped(usize),
    }
    let mut items: Vec<(i32, usize, DrawItem)> = Vec::new();
    for (ord_idx, &lid) in draw_order.iter().enumerate() {
        items.push((rig.links[lid.0].z_order, ord_idx, DrawItem::Link(lid)));
    }
    for (si, sm) in rig.skinned_meshes.iter().enumerate() {
        items.push((sm.z_order, draw_order.len() + si, DrawItem::Skinned(si)));
    }
    for (ci, cl) in rig.cloths.iter().enumerate() {
        items.push((
            cl.z_order,
            draw_order.len() + rig.skinned_meshes.len() + ci,
            DrawItem::Cloth(ci),
        ));
    }
    for (pi, ep) in rig.equipped_props.iter().enumerate() {
        items.push((
            ep.z_order,
            draw_order.len() + rig.skinned_meshes.len() + rig.cloths.len() + pi,
            DrawItem::Equipped(pi),
        ));
    }
    items.sort_by_key(|&(z, ord, _)| (z, ord));

    // 3. Rasterize meshes & outlines back-to-front
    for (_, _, item) in items {
        match item {
            DrawItem::Link(lid) => {
                let link = &rig.links[lid.0];
                let tf = &poses[lid.0];
                let is_red = red_links.contains(&lid);
                if let Some(ref mesh) = link.mesh {
                    let fill = if is_red {
                        [238, 48, 42, 255]
                    } else {
                        color_f32_to_u8(mesh.style.fill)
                    };
                    let screen_pts: Vec<(f64, f64)> = mesh
                        .positions
                        .iter()
                        .map(|&p| cam.project(tf.transform_point(p)))
                        .collect();
                    for &[i0, i1, i2] in &mesh.indices {
                        canvas.fill_triangle(
                            screen_pts[i0 as usize],
                            screen_pts[i1 as usize],
                            screen_pts[i2 as usize],
                            fill,
                        );
                    }
                    if let Some((stroke_rgba, stroke_w)) = mesh.style.stroke {
                        let scol = if is_red {
                            [160, 12, 12, 255]
                        } else {
                            color_f32_to_u8(stroke_rgba)
                        };
                        let sr = (stroke_w * cam.scale_px_per_m * 0.5).clamp(0.6 * ss, 3.0 * ss);
                        let n_o = mesh.outline.len();
                        for k in 0..n_o {
                            let a = cam.project(tf.transform_point(mesh.outline[k]));
                            let b = cam.project(tf.transform_point(mesh.outline[(k + 1) % n_o]));
                            canvas.draw_segment(a, b, sr, scol);
                        }
                    }
                    // Rotating rim & spokes for wheel links so spin is visually unmistakable
                    if link.tags.iter().any(|t| t == "wheel") {
                        let bb = mesh.aabb();
                        let r_w = 0.5 * bb.size().x.min(bb.size().y);
                        let hub = cam.project(tf.transform_point(Vec2::ZERO));
                        for k in 0..4 {
                            let ang = (k as f64) * std::f64::consts::FRAC_PI_2;
                            let tip_l = Vec2::from_angle(ang) * (r_w * 0.78);
                            let tip_s = cam.project(tf.transform_point(tip_l));
                            let col = if k == 0 { [248, 198, 62, 255] } else { [186, 196, 212, 230] };
                            canvas.draw_segment(hub, tip_s, (1.2 * ss).max(1.0), col);
                        }
                        canvas.draw_circle(hub.0, hub.1, 3.2 * ss, [230, 236, 244, 255]);
                    }
                    // Subtle eye indicator on head links so character facing direction reads instantly
                    if link.tags.iter().any(|t| t == "head") {
                        // Head bone points +Y in world (local +X), so facing right (+X world) is local -Y!
                        let eye_l = Vec2::new(0.14, -0.065);
                        let eye_s = cam.project(tf.transform_point(eye_l));
                        canvas.draw_circle(eye_s.0, eye_s.1, 2.4 * ss, [26, 30, 38, 255]);
                        canvas.draw_circle(eye_s.0 - 0.6 * ss, eye_s.1 - 0.6 * ss, 0.8 * ss, [250, 252, 255, 255]);
                    }
                } else {
                    // Render EdgeChain colliders if link has no fill mesh
                    for col in &link.colliders {
                        if let Shape2D::EdgeChain { points, closed } = col {
                            let n_p = points.len();
                            let segs = if *closed { n_p } else { n_p.saturating_sub(1) };
                            for k in 0..segs {
                                let a = cam.project(tf.transform_point(points[k]));
                                let b = cam.project(tf.transform_point(points[(k + 1) % n_p]));
                                canvas.draw_segment(a, b, 1.4 * ss, [68, 76, 92, 255]);
                            }
                        }
                    }
                }
            }
            DrawItem::Skinned(si) => {
                let sm = &rig.skinned_meshes[si];
                let deformed = deform_skinned_mesh_2d(sm, poses);
                let fill = color_f32_to_u8(sm.mesh.style.fill);
                let screen_pts: Vec<(f64, f64)> =
                    deformed.iter().map(|&p| cam.project(p)).collect();
                for &[i0, i1, i2] in &sm.mesh.indices {
                    canvas.fill_triangle(
                        screen_pts[i0 as usize],
                        screen_pts[i1 as usize],
                        screen_pts[i2 as usize],
                        fill,
                    );
                }
                // Deformed boundary outline stroke (boundary edges have no opposite half-edge)
                if let Some((stroke_rgba, stroke_w)) = sm.mesh.style.stroke {
                    let scol = color_f32_to_u8(stroke_rgba);
                    let sr = (stroke_w * cam.scale_px_per_m * 0.5).clamp(0.7 * ss, 2.8 * ss);
                    let mut edge_set: HashSet<(u32, u32)> = HashSet::with_capacity(sm.mesh.indices.len() * 3);
                    for &[a, b, c] in &sm.mesh.indices {
                        edge_set.insert((a, b));
                        edge_set.insert((b, c));
                        edge_set.insert((c, a));
                    }
                    for &(u, v) in &edge_set {
                        if !edge_set.contains(&(v, u)) {
                            canvas.draw_segment(screen_pts[u as usize], screen_pts[v as usize], sr, scol);
                        }
                    }
                }
            }
            DrawItem::Cloth(ci) => {
                let cloth = &rig.cloths[ci];
                let verts = cloth_verts
                    .get(ci)
                    .map(Vec::as_slice)
                    .unwrap_or(&cloth.rest_positions);
                let screen_pts: Vec<(f64, f64)> = verts.iter().map(|&p| cam.project(p)).collect();
                for &[i0, i1, i2] in &cloth.triangles {
                    let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
                    // Subtle fold/hem shading based on UV & triangle slope so cloth reads richly layered
                    let u_avg = (cloth.uvs[a][0] + cloth.uvs[b][0] + cloth.uvs[c][0]) / 3.0;
                    let v_avg = (cloth.uvs[a][1] + cloth.uvs[b][1] + cloth.uvs[c][1]) / 3.0;
                    let shade = (0.86 + 0.18 * (1.0 - u_avg) - 0.10 * v_avg).clamp(0.72, 1.08);
                    let col = color_f32_to_u8([
                        (cloth.color[0] * shade).min(1.0),
                        (cloth.color[1] * shade).min(1.0),
                        (cloth.color[2] * shade).min(1.0),
                        cloth.color[3],
                    ]);
                    canvas.fill_triangle(screen_pts[a], screen_pts[b], screen_pts[c], col);
                }
                if let Some((stroke_rgba, stroke_w)) = cloth.stroke {
                    let scol = color_f32_to_u8(stroke_rgba);
                    let sr = (stroke_w * cam.scale_px_per_m * 0.5).clamp(0.6 * ss, 2.8 * ss);
                    let n_o = cloth.outline_indices.len();
                    for k in 0..n_o {
                        let a = screen_pts[cloth.outline_indices[k]];
                        let b = screen_pts[cloth.outline_indices[(k + 1) % n_o]];
                        canvas.draw_segment(a, b, sr, scol);
                    }
                }
            }
            DrawItem::Equipped(pi) => {
                let prop = &rig.equipped_props[pi];
                let p_tf = poses.get(prop.parent.0).copied().unwrap_or(Transform2D::IDENTITY);
                let tf = p_tf.compose(&Transform2D::from_pos_angle(prop.local_offset, prop.local_angle));
                let fill = color_f32_to_u8(prop.mesh.style.fill);
                let screen_pts: Vec<(f64, f64)> = prop
                    .mesh
                    .positions
                    .iter()
                    .map(|&p| cam.project(tf.transform_point(p)))
                    .collect();
                for &[i0, i1, i2] in &prop.mesh.indices {
                    canvas.fill_triangle(
                        screen_pts[i0 as usize],
                        screen_pts[i1 as usize],
                        screen_pts[i2 as usize],
                        fill,
                    );
                }
                if let Some((stroke_rgba, stroke_w)) = prop.mesh.style.stroke {
                    let scol = color_f32_to_u8(stroke_rgba);
                    let sr = (stroke_w * cam.scale_px_per_m * 0.5).clamp(0.6 * ss, 3.0 * ss);
                    let n_o = prop.mesh.outline.len();
                    for k in 0..n_o {
                        let a = cam.project(tf.transform_point(prop.mesh.outline[k]));
                        let b = cam.project(tf.transform_point(prop.mesh.outline[(k + 1) % n_o]));
                        canvas.draw_segment(a, b, sr, scol);
                    }
                }
            }
        }
    }

    // 4. Optional bone wedges, joint pins, IK targets & collision markers
    if opts.draw_bones {
        for link in &rig.links {
            let tf = &poses[link.id.0];
            if let Some(len) = link.bone_length {
                let h = cam.project(tf.pos);
                let t = cam.project(tf.transform_point(Vec2::new(len, 0.0)));
                canvas.draw_bone_wedge(h, t, [245, 210, 62, 165]);
                canvas.draw_circle(h.0, h.1, 2.2 * ss, [252, 232, 92, 235]);
            }
        }
        for j in &rig.joints {
            let p = cam.project(poses[j.parent.0].transform_point(j.anchor_parent));
            canvas.draw_circle(p.0, p.1, 2.5 * ss, [28, 34, 44, 220]);
            canvas.draw_circle(p.0, p.1, 1.4 * ss, [250, 214, 72, 255]);
        }
        for ik in &rig.ik_constraints {
            // Render live end-effector position of the IK chain (or rest target if empty)
            let live_pt = ik
                .bones
                .last()
                .map(|&bid| {
                    let len = rig.links[bid.0].bone_length.unwrap_or(0.0);
                    poses[bid.0].transform_point(Vec2::new(len, 0.0))
                })
                .unwrap_or(ik.target_world);
            let p = cam.project(live_pt);
            let arm = 5.0 * ss;
            canvas.draw_segment((p.0 - arm, p.1), (p.0 + arm, p.1), 0.9 * ss, [36, 198, 112, 235]);
            canvas.draw_segment((p.0, p.1 - arm), (p.0, p.1 + arm), 0.9 * ss, [36, 198, 112, 235]);
        }
    }

    for &hp in hit_points {
        let p = cam.project(hp);
        let arm = 6.0 * ss;
        canvas.draw_segment((p.0 - arm, p.1 - arm), (p.0 + arm, p.1 + arm), 1.4 * ss, [248, 38, 34, 255]);
        canvas.draw_segment((p.0 - arm, p.1 + arm), (p.0 + arm, p.1 - arm), 1.4 * ss, [248, 38, 34, 255]);
    }
}

/// Render gamedev overlays on a 2D canvas: sockets (cyan diamond), active weapon smear arcs, and active hitboxes/i-frames.
pub fn render_gamedev_overlays_2d(
    canvas: &mut Canvas2D,
    cam: &OrthoCamera2D,
    rig: &Rig2D,
    clip: Option<&Clip2D>,
    poses: &[Transform2D],
    t: f64,
    ssaa: usize,
) {
    let ss = ssaa.max(1) as f64;
    // 1. Named attachment sockets (cyan diamond markers)
    for sock in &rig.sockets {
        let p = cam.project(poses[sock.parent.0].transform_point(sock.local_offset));
        let d = 4.5 * ss;
        let col = [62, 212, 232, 235];
        canvas.draw_segment((p.0, p.1 - d), (p.0 + d, p.1), 1.0 * ss, col);
        canvas.draw_segment((p.0 + d, p.1), (p.0, p.1 + d), 1.0 * ss, col);
        canvas.draw_segment((p.0, p.1 + d), (p.0 - d, p.1), 1.0 * ss, col);
        canvas.draw_segment((p.0 - d, p.1), (p.0, p.1 - d), 1.0 * ss, col);
    }

    let Some(c) = clip else { return };

    // 2. Procedural weapon smear arcs during active strike window
    for sm in &c.smear_arcs {
        if t >= sm.start_time - 1e-4 && t <= sm.end_time + 0.04 {
            let trail_start = sm.start_time.max(t - 0.14);
            let trail_end = t.min(sm.end_time);
            if trail_end <= trail_start + 1e-5 {
                continue;
            }
            let steps = 8usize;
            let mut bases = Vec::with_capacity(steps + 1);
            let mut tips = Vec::with_capacity(steps + 1);
            for k in 0..=steps {
                let tk = trail_start + (trail_end - trail_start) * (k as f64) / (steps as f64);
                let tf = c.sample_link_pose(sm.bone, tk).unwrap_or(poses[sm.bone.0]);
                bases.push(cam.project(tf.transform_point(sm.base_local)));
                tips.push(cam.project(tf.transform_point(sm.tip_local)));
            }
            for k in 0..steps {
                let alpha = (((k + 1) as f32) / (steps as f32)) * sm.color[3];
                let col = color_f32_to_u8([sm.color[0], sm.color[1], sm.color[2], alpha]);
                canvas.fill_triangle(bases[k], tips[k], tips[k + 1], col);
                canvas.fill_triangle(bases[k], tips[k + 1], bases[k + 1], col);
            }
        }
    }

    // 3. Active combat hitboxes / hurtboxes / i-frames
    for hb in &c.hitboxes {
        if t >= hb.start_time - 1e-4 && t <= hb.end_time + 1e-4 {
            let center = cam.project(poses[hb.bone.0].transform_point(hb.local_offset));
            let r_px = (hb.radius * cam.scale_px_per_m).max(6.0 * ss);
            let (fill_c, ring_c) = match hb.kind {
                bonedry_core::HitboxKind::Hitbox => ([242, 68, 52, 64], [248, 72, 54, 230]),
                bonedry_core::HitboxKind::Hurtbox => ([244, 198, 54, 52], [246, 200, 56, 220]),
                bonedry_core::HitboxKind::IFrame => ([68, 206, 240, 58], [72, 212, 245, 225]),
            };
            canvas.draw_circle(center.0, center.1, r_px, fill_c);
            let segs = 20usize;
            for k in 0..segs {
                let a0 = 2.0 * std::f64::consts::PI * (k as f64) / (segs as f64);
                let a1 = 2.0 * std::f64::consts::PI * ((k + 1) as f64) / (segs as f64);
                let p0 = (center.0 + r_px * a0.cos(), center.1 + r_px * a0.sin());
                let p1 = (center.0 + r_px * a1.cos(), center.1 + r_px * a1.sin());
                canvas.draw_segment(p0, p1, 1.1 * ss, ring_c);
            }
        }
    }

    // 4. Live 2D Facial Blink & Lip-Sync Mouth Overlay on head-tagged links
    if let Some(ref fac) = c.facial {
        let nf = c.times.len().max(1);
        let u = if c.duration > 1e-6 {
            (t / c.duration).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let fi = ((u * ((nf - 1) as f64)).round() as usize).min(nf - 1);
        let blink = *fac.blink_weights.get(fi).unwrap_or(&0.0);
        let jaw = *fac.jaw_open.get(fi).unwrap_or(&0.0);
        for l in &rig.links {
            if l.tags.iter().any(|tg| tg == "head") {
                let tf = &poses[l.id.0];
                if blink > 0.45 {
                    let eye_s = cam.project(tf.transform_point(Vec2::new(0.14, -0.065)));
                    canvas.draw_circle(eye_s.0, eye_s.1, 3.0 * ss, [238, 198, 162, 255]);
                    canvas.draw_segment(
                        (eye_s.0 - 3.2 * ss, eye_s.1),
                        (eye_s.0 + 3.2 * ss, eye_s.1),
                        1.4 * ss,
                        [28, 32, 42, 255],
                    );
                }
                if jaw > 0.12 {
                    let mouth_s = cam.project(tf.transform_point(Vec2::new(0.075, -0.078)));
                    let r_m = (1.6 + 2.8 * (jaw as f64)) * ss;
                    canvas.draw_circle(mouth_s.0, mouth_s.1, r_m, [132, 34, 42, 255]);
                }
            }
        }
    }
}

/// Helper to compute union swept world AABB for a `Rig2D` with optional `Clip2D`.
#[must_use]
pub fn compute_framing_aabb_2d(rig: &Rig2D, clip: Option<&Clip2D>) -> Aabb2 {
    let mut bb = match clip {
        Some(c) => c.swept_world_aabb(rig),
        None => {
            let mut acc = Aabb2::EMPTY;
            for l in &rig.links {
                if let Some(ref m) = l.mesh {
                    acc = acc.union(&m.aabb().transformed(&l.rest_world));
                }
                for col in &l.colliders {
                    acc = acc.union(&col.local_aabb().transformed(&l.rest_world));
                }
                if let Some(len) = l.bone_length {
                    acc.expand_point(l.rest_world.pos);
                    acc.expand_point(l.rest_world.transform_point(Vec2::new(len, 0.0)));
                }
            }
            for sm in &rig.skinned_meshes {
                acc = acc.union(&sm.mesh.aabb().transformed(&sm.rest_world));
            }
            if acc.is_empty() {
                Aabb2 { min: Vec2::splat(-0.5), max: Vec2::splat(0.5) }
            } else {
                acc
            }
        }
    };
    if let Some(gy) = rig.ground_y {
        bb.min.y = bb.min.y.min(gy - 0.05);
    }
    bb
}

/// Collect colliding link IDs and hit points near time `t` from a `LintReport`.
#[must_use]
pub fn collect_hits_at_time_2d(
    lint: Option<&LintReport>,
    t: f64,
    half_bin: f64,
    single_tile: bool,
) -> (HashSet<LinkId>, Vec<Vec2>) {
    let mut red = HashSet::new();
    let mut pts = Vec::new();
    if let Some(rep) = lint {
        for col in &rep.collisions {
            if (col.toi - t).abs() <= half_bin + 1e-6 || single_tile {
                red.insert(col.link_a);
                red.insert(col.link_b);
                pts.push(Vec2::new(col.contact_point.x, col.contact_point.y));
            }
        }
    }
    (red, pts)
}
