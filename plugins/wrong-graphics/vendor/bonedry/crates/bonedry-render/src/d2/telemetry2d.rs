//! Zero-GPU 2D RL & Kinematics Telemetry Sheet PNG Renderer (`.telemetry.png`).
//!
//! Renders a 1600×1120 composite PNG:
//! - Top (`1600×640`): 4×2 8-frame 2×2-SSAA orthographic contact sheet with HUD timestamps
//! - Bottom (`1600×480`): 3 analytical telemetry panels:
//!   1. 2D End-Effector XY Trajectory Map + Static Obstacle Circles
//!   2. Joint Angles `q(t)` over `[0, duration]`
//!   3. End-Effector Speed `||v_ee(t)||` + Lint/Duration/Peak Telemetry Summary

use crate::d2::raster2d::{
    collect_hits_at_time_2d, compute_framing_aabb_2d, render_rig_frame_2d, sample_cloth_verts_2d,
    Canvas2D, Frame2DRenderOpts, OrthoCamera2D,
};
use crate::png::encode_rgb_png;
use bonedry_core::d2::angle_diff;
use bonedry_core::{Clip2D, LintReport, Rig2D, Vec2};

fn put_px(buf: &mut [u8], w: usize, h: usize, x: i32, y: i32, c: [u8; 3]) {
    if x >= 0 && y >= 0 && (x as usize) < w && (y as usize) < h {
        let i = ((y as usize) * w + (x as usize)) * 3;
        buf[i] = c[0];
        buf[i + 1] = c[1];
        buf[i + 2] = c[2];
    }
}

#[allow(clippy::too_many_arguments)]
fn fill_rect(buf: &mut [u8], w: usize, h: usize, x0: usize, y0: usize, rw: usize, rh: usize, c: [u8; 3]) {
    let x1 = (x0 + rw).min(w);
    let y1 = (y0 + rh).min(h);
    for y in y0..y1 {
        for x in x0..x1 {
            let i = (y * w + x) * 3;
            buf[i] = c[0];
            buf[i + 1] = c[1];
            buf[i + 2] = c[2];
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn stroke_rect(buf: &mut [u8], w: usize, h: usize, x0: usize, y0: usize, rw: usize, rh: usize, c: [u8; 3]) {
    if rw < 2 || rh < 2 {
        return;
    }
    for x in x0..(x0 + rw).min(w) {
        put_px(buf, w, h, x as i32, y0 as i32, c);
        put_px(buf, w, h, x as i32, (y0 + rh - 1) as i32, c);
    }
    for y in y0..(y0 + rh).min(h) {
        put_px(buf, w, h, x0 as i32, y as i32, c);
        put_px(buf, w, h, (x0 + rw - 1) as i32, y as i32, c);
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_line(buf: &mut [u8], w: usize, h: usize, x0: f64, y0: f64, x1: f64, y1: f64, c: [u8; 3], thick: i32) {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let steps = dx.abs().max(dy.abs()).ceil().max(1.0) as i32;
    let r = (thick / 2).max(0);
    for s in 0..=steps {
        let t = (s as f64) / (steps as f64);
        let px = (x0 + dx * t).round() as i32;
        let py = (y0 + dy * t).round() as i32;
        for oy in -r..=r {
            for ox in -r..=r {
                put_px(buf, w, h, px + ox, py + oy, c);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_circle(buf: &mut [u8], w: usize, h: usize, cx: f64, cy: f64, rad: f64, c: [u8; 3], filled: bool) {
    let ri = rad.ceil() as i32;
    let r2 = rad * rad;
    let inner2 = (rad - 1.6).max(0.0).powi(2);
    for oy in -ri..=ri {
        for ox in -ri..=ri {
            let d2 = (ox * ox + oy * oy) as f64;
            if d2 <= r2 && (filled || d2 >= inner2) {
                put_px(buf, w, h, cx.round() as i32 + ox, cy.round() as i32 + oy, c);
            }
        }
    }
}

fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        _ => [0x00; 7],
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_text(buf: &mut [u8], w: usize, h: usize, x0: usize, y0: usize, text: &str, c: [u8; 3], scale: usize) {
    let sc = scale.max(1);
    for (ci, ch) in text.chars().enumerate() {
        let g = glyph_5x7(ch.to_ascii_uppercase());
        let gx = x0 + ci * 6 * sc;
        for (ry, &row) in g.iter().enumerate() {
            for rx in 0..5 {
                if (row >> (4 - rx)) & 1 != 0 {
                    fill_rect(buf, w, h, gx + rx * sc, y0 + ry * sc, sc, sc, c);
                }
            }
        }
    }
}

/// Render a 1600×1120 2D telemetry PNG combining 8 orthographic SSAA frames and 3 live trajectory plots.
#[must_use]
pub fn render_telemetry_sheet_2d_png(
    rig: &Rig2D,
    clip: Option<&Clip2D>,
    lint: Option<&LintReport>,
) -> Vec<u8> {
    let total_w = 1600usize;
    let top_h = 640usize;
    let bot_h = 480usize;
    let total_h = top_h + bot_h;
    let mut rgb = vec![14u8; total_w * total_h * 3];

    // Background fill
    fill_rect(&mut rgb, total_w, total_h, 0, 0, total_w, total_h, [14, 16, 22]);

    // 1. Top 4x2 contact sheet (each tile 400x320, 2x2 SSAA, dark theme)
    let cols = 4usize;
    let rows = 2usize;
    let tw = total_w / cols;
    let th = top_h / rows;
    let n_tiles = cols * rows;
    let ss = 2usize;
    let swept_bb = compute_framing_aabb_2d(rig, clip);
    let cam = OrthoCamera2D::fit_aabb(&swept_bb, tw * ss, th * ss, 0.14);
    let duration = clip.map(|c| c.duration).unwrap_or(0.0);
    let half_bin = if duration > 0.0 { 0.5 * duration / ((n_tiles - 1) as f64) } else { 0.0 };

    for ti in 0..n_tiles {
        let t = clip
            .map(|c| c.duration * (ti as f64) / ((n_tiles - 1) as f64))
            .unwrap_or(0.0);
        let poses = match clip {
            Some(c) => c.sample_all_links(rig, t),
            None => rig.links.iter().map(|l| l.rest_world).collect(),
        };
        let draw_order = match clip {
            Some(c) => c.draw_order_at(rig, t),
            None => rig.draw_order_links(),
        };
        let (red_links, hit_points) = collect_hits_at_time_2d(lint, t, half_bin, false);

        let cloth_verts = sample_cloth_verts_2d(rig, clip, t);
        let mut canvas = Canvas2D::new_studio(tw * ss, th * ss, true);
        render_rig_frame_2d(
            &mut canvas,
            &cam,
            rig,
            &poses,
            &cloth_verts,
            &draw_order,
            &red_links,
            &hit_points,
            Frame2DRenderOpts {
                draw_grid: true,
                draw_bones: true,
                dark_theme: true,
                ssaa: ss,
            },
        );
        let tile_rgb = canvas.downsample_box_rgb(ss);
        let ox = (ti % cols) * tw;
        let oy = (ti / cols) * th;
        for y in 0..th {
            for x in 0..tw {
                let px = tile_rgb[y * tw + x];
                let dst = ((oy + y) * total_w + (ox + x)) * 3;
                rgb[dst] = px[0];
                rgb[dst + 1] = px[1];
                rgb[dst + 2] = px[2];
            }
        }
        stroke_rect(&mut rgb, total_w, total_h, ox, oy, tw, th, [44, 48, 60]);
        let label = format!("F{:02} {:.2}S", ti + 1, t);
        fill_rect(&mut rgb, total_w, total_h, ox + 10, oy + 10, label.len() * 6 + 10, 15, [22, 26, 36]);
        stroke_rect(&mut rgb, total_w, total_h, ox + 10, oy + 10, label.len() * 6 + 10, 15, [70, 78, 96]);
        draw_text(&mut rgb, total_w, total_h, ox + 15, oy + 14, &label, [232, 238, 248], 1);
    }

    // 2. Bottom 3 Telemetry Plot Cards
    let pad = 16usize;
    let card_w = (total_w - pad * 4) / 3;
    let card_h = bot_h - pad * 2;
    let cy0 = top_h + pad;

    let card_bg = [20, 23, 31];
    let card_border = [48, 54, 68];
    let grid_col = [34, 38, 48];
    let title_col = [238, 174, 82];
    let sub_col = [154, 166, 186];

    // Pick end-effector link (last non-static link)
    let ee_lid = rig
        .links
        .iter()
        .rev()
        .find(|l| !l.is_static)
        .map(|l| l.id)
        .unwrap_or(rig.root);
    let ee_tip_local = Vec2::new(rig.links[ee_lid.0].bone_length.unwrap_or(0.0), 0.0);

    let n_frames = clip.map(|c| c.num_frames()).unwrap_or(1).max(1);
    let mut ee_pts = Vec::with_capacity(n_frames);
    let mut ee_speeds = Vec::with_capacity(n_frames);
    let mut joint_series: Vec<Vec<f64>> = vec![Vec::with_capacity(n_frames); rig.joints.len()];

    if let Some(c) = clip {
        let dt = (c.duration / ((n_frames - 1).max(1) as f64)).max(1e-5);
        for fi in 0..n_frames {
            let t = c.times[fi];
            let poses = c.sample_all_links(rig, t);
            let tip = poses[ee_lid.0].transform_point(ee_tip_local);
            ee_pts.push(tip);
            for (ji, j) in rig.joints.iter().enumerate() {
                let rel = angle_diff(
                    poses[j.parent.0].rot.angle() + j.rest_rel_angle,
                    poses[j.child.0].rot.angle(),
                );
                joint_series[ji].push(rel.to_degrees());
            }
        }
        for fi in 0..n_frames {
            let spd = if fi == 0 {
                if n_frames > 1 { ee_pts[1].distance(ee_pts[0]) / dt } else { 0.0 }
            } else {
                ee_pts[fi].distance(ee_pts[fi - 1]) / dt
            };
            ee_speeds.push(spd);
        }
    } else {
        ee_pts.push(rig.links[ee_lid.0].rest_world.transform_point(ee_tip_local));
        ee_speeds.push(0.0);
    }

    // --- Card 1: 2D End-Effector XY Trajectory Map + Obstacle Circles ---
    let c1x = pad;
    fill_rect(&mut rgb, total_w, total_h, c1x, cy0, card_w, card_h, card_bg);
    stroke_rect(&mut rgb, total_w, total_h, c1x, cy0, card_w, card_h, card_border);
    draw_text(&mut rgb, total_w, total_h, c1x + 14, cy0 + 12, "2D END-EFFECTOR XY TRAJECTORY", title_col, 1);

    let px0 = c1x + 28;
    let py0 = cy0 + 38;
    let pw = card_w - 56;
    let ph = card_h - 68;
    fill_rect(&mut rgb, total_w, total_h, px0, py0, pw, ph, [14, 16, 22]);
    stroke_rect(&mut rgb, total_w, total_h, px0, py0, pw, ph, grid_col);
    for k in 1..4 {
        let gx = px0 + (pw * k) / 4;
        let gy = py0 + (ph * k) / 4;
        draw_line(&mut rgb, total_w, total_h, gx as f64, py0 as f64, gx as f64, (py0 + ph) as f64, grid_col, 1);
        draw_line(&mut rgb, total_w, total_h, px0 as f64, gy as f64, (px0 + pw) as f64, gy as f64, grid_col, 1);
    }

    let mut min_p = Vec2::splat(f64::INFINITY);
    let mut max_p = Vec2::splat(f64::NEG_INFINITY);
    for &p in &ee_pts {
        min_p = min_p.min(p);
        max_p = max_p.max(p);
    }
    let mut obstacles: Vec<(Vec2, f64)> = Vec::new();
    for l in &rig.links {
        if l.is_static && l.id != rig.root {
            if let Some(ref m) = l.mesh {
                let bb = m.aabb();
                let c = l.rest_world.transform_point(bb.center());
                let r = (0.5 * bb.diagonal()).max(0.03);
                obstacles.push((c, r));
                min_p = min_p.min(c - Vec2::splat(r));
                max_p = max_p.max(c + Vec2::splat(r));
            }
        }
    }
    let span = (max_p - min_p).max(Vec2::splat(0.2));
    let pad_m = span * 0.16;
    let bmin = min_p - pad_m;
    let bmax = max_p + pad_m;
    let scale_xy = ((pw as f64) / (bmax.x - bmin.x)).min((ph as f64) / (bmax.y - bmin.y));
    let mid_w = (bmin + bmax) * 0.5;
    let map_xy = |p: Vec2| -> (f64, f64) {
        (
            px0 as f64 + pw as f64 * 0.5 + (p.x - mid_w.x) * scale_xy,
            py0 as f64 + ph as f64 * 0.5 - (p.y - mid_w.y) * scale_xy,
        )
    };
    for &(oc, orad) in &obstacles {
        let (cx, cy) = map_xy(oc);
        draw_circle(&mut rgb, total_w, total_h, cx, cy, (orad * scale_xy).max(4.0), [220, 72, 68], false);
    }
    for i in 1..ee_pts.len() {
        let u = (i as f64) / (ee_pts.len().max(2) as f64);
        let col = [
            (88.0 + 150.0 * u) as u8,
            (212.0 - 44.0 * u) as u8,
            (226.0 - 148.0 * u) as u8,
        ];
        let a = map_xy(ee_pts[i - 1]);
        let b = map_xy(ee_pts[i]);
        draw_line(&mut rgb, total_w, total_h, a.0, a.1, b.0, b.1, col, 3);
    }
    if let Some(&p0) = ee_pts.first() {
        let (x, y) = map_xy(p0);
        draw_circle(&mut rgb, total_w, total_h, x, y, 5.0, [94, 224, 134], true);
    }
    if let Some(&p1) = ee_pts.last() {
        let (x, y) = map_xy(p1);
        draw_circle(&mut rgb, total_w, total_h, x, y, 5.0, [242, 170, 74], true);
    }
    let ee_info = format!("EE: {}  PTS: {}", rig.links[ee_lid.0].name, ee_pts.len());
    draw_text(&mut rgb, total_w, total_h, px0, cy0 + card_h - 18, &ee_info, sub_col, 1);

    // --- Card 2: Joint Angle Trajectories q(t) ---
    let c2x = pad * 2 + card_w;
    fill_rect(&mut rgb, total_w, total_h, c2x, cy0, card_w, card_h, card_bg);
    stroke_rect(&mut rgb, total_w, total_h, c2x, cy0, card_w, card_h, card_border);
    draw_text(&mut rgb, total_w, total_h, c2x + 14, cy0 + 12, "JOINT ANGLES DEG OVER TIME", title_col, 1);

    let jx0 = c2x + 28;
    fill_rect(&mut rgb, total_w, total_h, jx0, py0, pw, ph, [14, 16, 22]);
    stroke_rect(&mut rgb, total_w, total_h, jx0, py0, pw, ph, grid_col);
    let palette: &[[u8; 3]] = &[
        [98, 210, 232],
        [242, 170, 74],
        [110, 218, 138],
        [238, 102, 104],
        [184, 134, 240],
        [236, 216, 98],
    ];
    let mut q_min = -45.0f64;
    let mut q_max = 45.0f64;
    for series in &joint_series {
        for &v in series {
            q_min = q_min.min(v);
            q_max = q_max.max(v);
        }
    }
    let q_span = (q_max - q_min).max(10.0);
    // Zero line
    let zero_y = py0 as f64 + ph as f64 * (1.0 - (0.0 - q_min) / q_span);
    draw_line(&mut rgb, total_w, total_h, jx0 as f64, zero_y, (jx0 + pw) as f64, zero_y, [58, 66, 82], 1);
    for (ji, series) in joint_series.iter().take(6).enumerate() {
        let col = palette[ji % palette.len()];
        for i in 1..series.len() {
            let x0 = jx0 as f64 + pw as f64 * ((i - 1) as f64) / ((series.len() - 1).max(1) as f64);
            let x1 = jx0 as f64 + pw as f64 * (i as f64) / ((series.len() - 1).max(1) as f64);
            let y0 = py0 as f64 + ph as f64 * (1.0 - (series[i - 1] - q_min) / q_span);
            let y1 = py0 as f64 + ph as f64 * (1.0 - (series[i] - q_min) / q_span);
            draw_line(&mut rgb, total_w, total_h, x0, y0, x1, y1, col, 2);
        }
    }
    let q_info = format!("RANGE: {:.0} TO {:.0} DEG  JOINTS: {}", q_min, q_max, rig.joints.len());
    draw_text(&mut rgb, total_w, total_h, jx0, cy0 + card_h - 18, &q_info, sub_col, 1);

    // --- Card 3: End-Effector Speed Profile + Summary ---
    let c3x = pad * 3 + card_w * 2;
    fill_rect(&mut rgb, total_w, total_h, c3x, cy0, card_w, card_h, card_bg);
    stroke_rect(&mut rgb, total_w, total_h, c3x, cy0, card_w, card_h, card_border);
    draw_text(&mut rgb, total_w, total_h, c3x + 14, cy0 + 12, "END-EFFECTOR SPEED AND LINT", title_col, 1);

    let sx0 = c3x + 28;
    fill_rect(&mut rgb, total_w, total_h, sx0, py0, pw, ph, [14, 16, 22]);
    stroke_rect(&mut rgb, total_w, total_h, sx0, py0, pw, ph, grid_col);
    let max_spd = ee_speeds.iter().copied().fold(0.1f64, f64::max) * 1.15;
    for i in 1..ee_speeds.len() {
        let x0 = sx0 as f64 + pw as f64 * ((i - 1) as f64) / ((ee_speeds.len() - 1).max(1) as f64);
        let x1 = sx0 as f64 + pw as f64 * (i as f64) / ((ee_speeds.len() - 1).max(1) as f64);
        let y0 = py0 as f64 + ph as f64 * (1.0 - ee_speeds[i - 1] / max_spd);
        let y1 = py0 as f64 + ph as f64 * (1.0 - ee_speeds[i] / max_spd);
        draw_line(&mut rgb, total_w, total_h, x0, y0, x1, y1, [110, 218, 138], 2);
    }
    let lint_str = match lint {
        Some(l) if !l.issues.is_empty() => format!("LINT: {} ISSUE(S)", l.issues.len()),
        _ => "LINT: 0 TOK CLEAN".to_string(),
    };
    let spd_info = format!("PEAK {:.2} M/S  DUR {:.2}S  {}", max_spd / 1.15, duration, lint_str);
    draw_text(&mut rgb, total_w, total_h, sx0, cy0 + card_h - 18, &spd_info, [110, 218, 138], 1);

    encode_rgb_png(total_w as u32, total_h as u32, &rgb)
}
