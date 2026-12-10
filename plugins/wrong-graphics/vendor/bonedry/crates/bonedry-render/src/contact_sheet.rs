use crate::png::encode_rgb_png;
use crate::raster::{Camera, Framebuffer};
use bonedry_bind::deform_skinned_mesh;
use bonedry_core::{Clip, LinkId, LintReport, RigGraph, Transform, TriMesh, Vec3};
use std::collections::HashSet;

#[derive(Debug, Clone)]
pub struct ContactSheetConfig {
    pub tile_width: usize,
    pub tile_height: usize,
    pub cols: usize,
    pub rows: usize,
    pub ssaa: usize,
    pub dark_theme: bool,
    pub draw_chrome: bool,
    pub draw_bones: bool,
    pub draw_ground_grid: bool,
}

impl Default for ContactSheetConfig {
    fn default() -> Self {
        #[allow(unused_mut)]
        let mut cfg = Self {
            tile_width: 320,
            tile_height: 240,
            cols: 4,
            rows: 2,
            ssaa: 2,
            dark_theme: false,
            draw_chrome: true,
            draw_bones: true,
            draw_ground_grid: true,
        };
        #[cfg(not(target_arch = "wasm32"))]
        {
            if let Ok(val) = std::env::var("BONEDRY_RENDER_TILE") {
                if let Some((w, h)) = val.split_once('x') {
                    if let (Ok(pw), Ok(ph)) = (w.parse::<usize>(), h.parse::<usize>()) {
                        cfg.tile_width = pw.clamp(128, 1920);
                        cfg.tile_height = ph.clamp(128, 1440);
                    }
                }
            }
            if let Ok(val) = std::env::var("BONEDRY_RENDER_SSAA") {
                if let Ok(s) = val.parse::<usize>() {
                    cfg.ssaa = s.clamp(1, 4);
                }
            }
            if std::env::var("BONEDRY_RENDER_DARK").map(|v| v == "1" || v == "true").unwrap_or(false) {
                cfg.dark_theme = true;
            }
            if std::env::var("BONEDRY_RENDER_BARE").map(|v| v == "1" || v == "true").unwrap_or(false) {
                cfg.draw_chrome = false;
            }
        }
        cfg
    }
}

/// Render a zero-GPU pure-Rust 8-frame (4x2) contact-sheet PNG evenly sampled over `[0, T]`,
/// automatically framing the swept union AABB and highlighting swept collisions in bright red.
pub fn render_contact_sheet_png(
    rig: &RigGraph,
    clip: Option<&Clip>,
    lint: Option<&LintReport>,
    cfg: &ContactSheetConfig,
) -> Vec<u8> {
    let n_tiles = cfg.cols * cfg.rows;
    let total_w = cfg.cols * cfg.tile_width;
    let total_h = cfg.rows * cfg.tile_height;
    let mut sheet_rgb = vec![220u8; total_w * total_h * 3];

    let swept_bb = match clip {
        Some(c) => c.swept_world_aabb(rig),
        None => {
            let mut bb = bonedry_core::Aabb::EMPTY;
            for l in &rig.links {
                if let Some(ref m) = l.mesh {
                    bb = bb.union(&m.aabb().transformed(&l.rest_world));
                }
            }
            for sm in &rig.skinned_meshes {
                bb = bb.union(&sm.mesh.aabb().transformed(&sm.rest_world));
            }
            for cl in &rig.cloths {
                bb = bb.union(&cl.aabb());
            }
            if bb.is_empty() {
                bonedry_core::Aabb { min: Vec3::splat(-0.5), max: Vec3::splat(0.5) }
            } else {
                bb
            }
        }
    };

    let center = swept_bb.center();
    let radius = (0.5 * swept_bb.diagonal()).max(0.15);
    let fov_deg: f64 = 38.0;
    let dist = radius / (0.5 * fov_deg.to_radians()).tan() * 1.35;
    // 3/4 front-right elevated studio camera (Z-up)
    let view_dir = Vec3::new(0.68, -0.62, 0.39).normalize_or_zero();
    let eye = center + view_dir * dist;
    let aspect = (cfg.tile_width as f64) / (cfg.tile_height.max(1) as f64);
    let cam = Camera::look_at(eye, center, Vec3::Z, fov_deg, aspect);

    let duration = clip.map(|c| c.duration).unwrap_or(0.0);
    let half_bin = if n_tiles > 1 && duration > 0.0 {
        0.5 * duration / ((n_tiles - 1) as f64)
    } else {
        0.0
    };

    for tile_idx in 0..n_tiles {
        let t = if let Some(c) = clip {
            if n_tiles > 1 {
                c.duration * (tile_idx as f64) / ((n_tiles - 1) as f64)
            } else {
                0.0
            }
        } else {
            0.0
        };

        let poses = match clip {
            Some(c) => c.sample_all_links(rig, t),
            None => rig.links.iter().map(|l| l.rest_world).collect(),
        };

        // Determine which links are in swept collision during this tile's time window
        let mut red_links: HashSet<LinkId> = HashSet::new();
        let mut hit_points: Vec<Vec3> = Vec::new();
        if let Some(rep) = lint {
            for col in &rep.collisions {
                if (col.toi - t).abs() <= half_bin + 1e-6 || n_tiles == 1 {
                    red_links.insert(col.link_a);
                    red_links.insert(col.link_b);
                    hit_points.push(col.contact_point);
                }
            }
        }

        let ss = cfg.ssaa.max(1);
        let rw = cfg.tile_width * ss;
        let rh = cfg.tile_height * ss;
        let scale_px = ((rw as f64) / 320.0).max(1.0);
        let line_r = (scale_px * 0.45).round() as i32;
        let joint_r = (scale_px * 2.2).round().max(2.0) as i32;
        let bone_joint_r = (scale_px * 1.8).round().max(2.0) as i32;
        let foot_r = (scale_px * 3.6).round().max(3.0) as i32;
        let hit_r = (scale_px * 4.2).round().max(4.0) as i32;
        let hit_arm = (scale_px * 7.5).round().max(7.0) as i32;

        let mut fb = Framebuffer::new_with_theme(rw, rh, cfg.dark_theme);

        // Subtle Z=min ground grid
        if cfg.draw_ground_grid {
            let gz = swept_bb.min.z;
            let span = radius * 1.4;
            let steps = 4i32;
            let grid_c = if cfg.dark_theme { [36, 38, 44] } else { [212, 217, 224] };
            let grid_r = (scale_px * 0.25).floor() as i32;
            for k in -steps..=steps {
                let off = (k as f64) / (steps as f64) * span;
                let a0 = Vec3::new(center.x - span, center.y + off, gz);
                let a1 = Vec3::new(center.x + span, center.y + off, gz);
                if let (Some(p0), Some(p1)) =
                    (cam.project(a0, fb.w, fb.h), cam.project(a1, fb.w, fb.h))
                {
                    fb.draw_thick_line_2d(p0.0 as i32, p0.1 as i32, p1.0 as i32, p1.1 as i32, grid_r, grid_c);
                }
                let b0 = Vec3::new(center.x + off, center.y - span, gz);
                let b1 = Vec3::new(center.x + off, center.y + span, gz);
                if let (Some(p0), Some(p1)) =
                    (cam.project(b0, fb.w, fb.h), cam.project(b1, fb.w, fb.h))
                {
                    fb.draw_thick_line_2d(p0.0 as i32, p0.1 as i32, p1.0 as i32, p1.1 as i32, grid_r, grid_c);
                }
            }
        }

        // Rasterize rigid links
        for (li, link) in rig.links.iter().enumerate() {
            if let Some(ref mesh) = link.mesh {
                let tint_red = red_links.contains(&link.id);
                fb.draw_mesh(mesh, &poses[li], &cam, (li + 1) as u16, tint_red);
            }
        }
        // Rasterize equipped weapons & props mounted on sockets
        for (pi, prop) in rig.equipped_props.iter().enumerate() {
            if let Some(p_tf) = poses.get(prop.parent.0) {
                let w_tf = p_tf.compose(&Transform::from_pos_rot(prop.local_offset, prop.local_rot));
                fb.draw_mesh(
                    &prop.mesh,
                    &w_tf,
                    &cam,
                    (rig.links.len() + rig.skinned_meshes.len() + rig.cloths.len() + 64 + pi) as u16,
                    false,
                );
            }
        }
        // Rasterize deformed organic skinned meshes (CoR / DQS / LBS)
        for (si, sm) in rig.skinned_meshes.iter().enumerate() {
            let deformed_pos = deform_skinned_mesh(sm, &poses);
            let mut deformed_mesh = TriMesh::new(sm.name.clone(), deformed_pos, sm.mesh.indices.clone());
            deformed_mesh.material = sm.mesh.material.clone();
            fb.draw_mesh(
                &deformed_mesh,
                &Transform::IDENTITY,
                &cam,
                (rig.links.len() + si + 1) as u16,
                false,
            );
        }
        // Rasterize 3D XPBD cloth garments (double-sided so inner & outer folds catch studio light)
        for (ci, cloth) in rig.cloths.iter().enumerate() {
            let verts = clip
                .and_then(|c| c.sample_cloth_positions(&cloth.name, t))
                .unwrap_or_else(|| cloth.rest_positions.clone());
            let mut tris = Vec::with_capacity(cloth.triangles.len() * 2);
            for &tri in &cloth.triangles {
                tris.push(tri);
                tris.push([tri[0], tri[2], tri[1]]);
            }
            let mut cm = TriMesh::new(cloth.name.clone(), verts, tris);
            cm.material.base_color = cloth.color;
            cm.material.roughness = 0.82;
            cm.material.metallic = 0.02;
            fb.draw_mesh(
                &cm,
                &Transform::IDENTITY,
                &cam,
                (rig.links.len() + rig.skinned_meshes.len() + ci + 1) as u16,
                false,
            );
        }
        // Rasterize guide-driven 3D groom curves as Z-buffered tapered hair ribbons
        for (gi, groom) in rig.grooms.iter().enumerate() {
            let cvs = groom.cvs_per_strand;
            if cvs < 2 {
                continue;
            }
            let sampled_pts: Option<(usize, Vec<Vec3>)> = clip.and_then(|c| {
                let gt = c.groom_tracks.iter().find(|t| t.groom_name == groom.name)?;
                if gt.frames.is_empty() || c.times.is_empty() {
                    return None;
                }
                let last = c.times.len().min(gt.frames.len()) - 1;
                let fi = c
                    .times
                    .partition_point(|&tk| tk <= t)
                    .saturating_sub(1)
                    .min(last);
                Some((gt.num_strands, gt.frames[fi].clone()))
            });
            let (n_strands, flat_pts) = sampled_pts.unwrap_or_else(|| {
                let flat: Vec<Vec3> = groom
                    .guide_rest_cvs
                    .iter()
                    .flat_map(|s| s.iter().copied())
                    .collect();
                (groom.guide_rest_cvs.len(), flat)
            });
            let view_dir = cam.forward;
            let mut verts = Vec::with_capacity(n_strands * cvs * 2);
            let mut tris = Vec::with_capacity(n_strands * (cvs - 1) * 4);
            for s in 0..n_strands {
                let base_src = s * cvs;
                if base_src + cvs > flat_pts.len() {
                    break;
                }
                let v_base = verts.len() as u32;
                for k in 0..cvs {
                    let p = flat_pts[base_src + k];
                    let tang = if k + 1 < cvs {
                        (flat_pts[base_src + k + 1] - p).normalize_or_zero()
                    } else {
                        (p - flat_pts[base_src + k - 1]).normalize_or_zero()
                    };
                    let mut side = tang.cross(view_dir).normalize_or_zero();
                    if side.length_sq() < 1e-6 {
                        side = Vec3::Y;
                    }
                    let u = (k as f64) / ((cvs - 1) as f64);
                    let hw = 0.5
                        * (groom.width_root + (groom.width_tip - groom.width_root) * u)
                            .max(0.0045);
                    verts.push(p - side * hw);
                    verts.push(p + side * hw);
                }
                for k in 0..(cvs - 1) {
                    let i0 = v_base + (k * 2) as u32;
                    let i1 = i0 + 1;
                    let i2 = i0 + 2;
                    let i3 = i0 + 3;
                    tris.push([i0, i1, i3]);
                    tris.push([i0, i3, i2]);
                    tris.push([i0, i3, i1]);
                    tris.push([i0, i2, i3]);
                }
            }
            if !tris.is_empty() {
                let mut gm = TriMesh::new(groom.name.clone(), verts, tris);
                gm.material.base_color = groom.color;
                gm.material.roughness = 0.65;
                fb.draw_mesh(
                    &gm,
                    &Transform::IDENTITY,
                    &cam,
                    (rig.links.len() + rig.skinned_meshes.len() + rig.cloths.len() + gi + 1) as u16,
                    false,
                );
            }
        }
        // Rasterize active 3D weapon smear ribbons during combat strikes
        if let Some(c) = clip {
            for (si, sm) in c.smear_arcs.iter().enumerate() {
                if t >= sm.start_time - 1e-4 && t <= sm.end_time + 0.04 {
                    let t0 = sm.start_time.max(t - 0.14);
                    let t1 = t.min(sm.end_time);
                    if t1 > t0 + 1e-5 {
                        let steps = 8usize;
                        let mut verts = Vec::with_capacity((steps + 1) * 2);
                        let mut tris = Vec::with_capacity(steps * 4);
                        for k in 0..=steps {
                            let tk = t0 + (t1 - t0) * (k as f64) / (steps as f64);
                            let tf = c.sample_link_pose(sm.bone, tk).unwrap_or(poses[sm.bone.0]);
                            verts.push(tf.transform_point(sm.base_local));
                            verts.push(tf.transform_point(sm.tip_local));
                        }
                        for k in 0..steps {
                            let b0 = (k * 2) as u32;
                            let t0i = b0 + 1;
                            let b1 = b0 + 2;
                            let t1i = b0 + 3;
                            tris.push([b0, t0i, t1i]);
                            tris.push([b0, t1i, b1]);
                            tris.push([b0, t1i, t0i]);
                            tris.push([b0, b1, t1i]);
                        }
                        let mut sm_mesh = TriMesh::new(sm.name.clone(), verts, tris);
                        sm_mesh.material.base_color = sm.color;
                        sm_mesh.material.roughness = 0.25;
                        fb.draw_mesh(
                            &sm_mesh,
                            &Transform::IDENTITY,
                            &cam,
                            (rig.links.len() + rig.skinned_meshes.len() + rig.cloths.len() + si + 1) as u16,
                            false,
                        );
                    }
                }
            }
        }
        fb.apply_silhouettes();

        // Joint / bone wireframe overlay (supports both rigid mechanical joints and skeletal bone segments)
        if cfg.draw_bones {
            if !rig.skinned_meshes.is_empty() {
                for (li, link) in rig.links.iter().enumerate() {
                    let head = poses[li].pos;
                    let tail = if let Some(tl) = link.bone_tail_local {
                        poses[li].transform_point(tl)
                    } else {
                        head
                    };
                    if let (Some(s0), Some(s1)) =
                        (cam.project(head, fb.w, fb.h), cam.project(tail, fb.w, fb.h))
                    {
                        let is_tail = link.tags.iter().any(|t| t == "tail");
                        let bcol = if is_tail { [240, 152, 42] } else { [76, 168, 244] };
                        fb.draw_thick_line_2d(s0.0 as i32, s0.1 as i32, s1.0 as i32, s1.1 as i32, line_r, bcol);
                        fb.draw_circle_2d(s0.0 as i32, s0.1 as i32, bone_joint_r, [252, 224, 72]);
                    }
                    // Green foot-contact indicator when foot link is planted on ground
                    if link.tags.iter().any(|t| t.starts_with("foot"))
                        && head.z <= link.rest_world.pos.z + 0.03
                    {
                        if let Some(sp) = cam.project(Vec3::new(head.x, head.y, swept_bb.min.z), fb.w, fb.h) {
                            fb.draw_circle_2d(sp.0 as i32, sp.1 as i32, foot_r, [52, 214, 108]);
                        }
                    }
                }
            } else {
                for j in &rig.joints {
                    let p_anchor = poses[j.parent.0].transform_point(j.anchor_parent);
                    let c_com = poses[j.child.0].transform_point(rig.links[j.child.0].inertial.com_local);
                    if let (Some(s0), Some(s1)) =
                        (cam.project(p_anchor, fb.w, fb.h), cam.project(c_com, fb.w, fb.h))
                    {
                        let bone_col = if j.is_loop_closure { [240, 152, 42] } else { [76, 168, 244] };
                        fb.draw_thick_line_2d(s0.0 as i32, s0.1 as i32, s1.0 as i32, s1.1 as i32, line_r, bone_col);
                        fb.draw_circle_2d(s0.0 as i32, s0.1 as i32, joint_r, [252, 224, 72]);
                    }
                }
            }
        }

        // Bright red swept-collision markers
        for hp in &hit_points {
            if let Some(sp) = cam.project(*hp, fb.w, fb.h) {
                let cx = sp.0 as i32;
                let cy = sp.1 as i32;
                fb.draw_circle_2d(cx, cy, hit_r, [245, 42, 42]);
                fb.draw_thick_line_2d(cx - hit_arm, cy, cx + hit_arm, cy, line_r, [245, 42, 42]);
                fb.draw_thick_line_2d(cx, cy - hit_arm, cx, cy + hit_arm, line_r, [245, 42, 42]);
            }
        }

        // Downsample SSAA buffer to final tile dimensions
        let mut tile_rgb = fb.downsample_box(ss);

        // Optional crisp 1x HUD text & tile border chrome
        if cfg.draw_chrome {
            let mut out_fb = Framebuffer {
                w: cfg.tile_width,
                h: cfg.tile_height,
                color: tile_rgb,
                depth: Vec::new(),
                obj_id: Vec::new(),
            };
            let label = format!("F{} {:.2}S", tile_idx, t);
            let txt_col = if cfg.dark_theme { [200, 204, 214] } else { [35, 42, 54] };
            out_fb.draw_text(8, 8, &label, txt_col);
            if !hit_points.is_empty() {
                out_fb.draw_text(out_fb.w as i32 - 28, 8, "HIT", [235, 36, 36]);
            }
            let border_col = if !hit_points.is_empty() {
                [220, 42, 42]
            } else if cfg.dark_theme {
                [38, 40, 46]
            } else {
                [185, 192, 204]
            };
            out_fb.draw_line_2d(0, 0, (out_fb.w - 1) as i32, 0, border_col);
            out_fb.draw_line_2d(0, (out_fb.h - 1) as i32, (out_fb.w - 1) as i32, (out_fb.h - 1) as i32, border_col);
            out_fb.draw_line_2d(0, 0, 0, (out_fb.h - 1) as i32, border_col);
            out_fb.draw_line_2d((out_fb.w - 1) as i32, 0, (out_fb.w - 1) as i32, (out_fb.h - 1) as i32, border_col);
            tile_rgb = out_fb.color;
        }

        // Blit tile into 4x2 contact sheet
        let col_idx = tile_idx % cfg.cols;
        let row_idx = tile_idx / cfg.cols;
        let ox = col_idx * cfg.tile_width;
        let oy = row_idx * cfg.tile_height;
        for y in 0..cfg.tile_height {
            for x in 0..cfg.tile_width {
                let px = tile_rgb[y * cfg.tile_width + x];
                let dst = ((oy + y) * total_w + (ox + x)) * 3;
                sheet_rgb[dst] = px[0];
                sheet_rgb[dst + 1] = px[1];
                sheet_rgb[dst + 2] = px[2];
            }
        }
    }

    encode_rgb_png(total_w as u32, total_h as u32, &sheet_rgb)
}
