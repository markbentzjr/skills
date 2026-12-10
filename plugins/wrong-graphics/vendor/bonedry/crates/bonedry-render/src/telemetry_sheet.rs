//! Pure-Rust zero-GPU 12-Keyframe + 4-Trajectory RL Physics Telemetry Contact Sheet Renderer.
//!
//! Renders a high-resolution dark-grid diagnostic sheet (`1920x1540` PNG, 2x2 SSAA):
//! - Top header bar + color legend
//! - 3x4 grid (12 key frames): isometric articulated humanoid with cyan/amber L/R legs,
//!   numbered L/R boot-plant markers stamped on the floor plane, active stance contact rings,
//!   magenta CoM ground projection, `x` feet midpoint, red CoM velocity vector, `FL/FR/HL/HR`
//!   contact pills, red torso impact flash + expanding shockwave ring + `HIT!` badge.
//! - Bottom row (4 top-down CoM & footprint trajectory plots) comparing 4 push-recovery runs
//!   (`UP @ 8.00S` vs `FELL @ ...S`).

use crate::png::encode_rgb_png;
use crate::raster::{Camera, Framebuffer};
use bonedry_core::{Clip, RigGraph, Vec3};
use bonedry_motion::{BalanceEpisodeTelemetry, RigEpisodeTelemetry};
use std::f64::consts::PI;

const BG_DARK: [u8; 3] = [10, 12, 16];
const GRID_LINE: [u8; 3] = [30, 36, 48];
const GRID_MAJOR: [u8; 3] = [44, 52, 68];
const CYAN: [u8; 3] = [46, 206, 245];
const CYAN_DIM: [u8; 3] = [28, 120, 152];
const AMBER: [u8; 3] = [245, 168, 44];
const AMBER_DIM: [u8; 3] = [150, 102, 28];
const MAGENTA: [u8; 3] = [235, 92, 198];
const RED_HIT: [u8; 3] = [232, 56, 56];
const GREEN_UP: [u8; 3] = [84, 218, 130];
const WHITE_HI: [u8; 3] = [238, 242, 248];
const TEXT_MID: [u8; 3] = [166, 174, 188];
const TEXT_DIM: [u8; 3] = [108, 116, 130];
const CHIP_OFF: [u8; 3] = [26, 30, 38];
const BORDER_NORMAL: [u8; 3] = [42, 48, 60];

fn blend_px(fb: &mut Framebuffer, x: i32, y: i32, rgb: [u8; 3], alpha: f32) {
    if x < 0 || y < 0 || (x as usize) >= fb.w || (y as usize) >= fb.h {
        return;
    }
    let idx = (y as usize) * fb.w + (x as usize);
    let dst = fb.color[idx];
    let a = alpha.clamp(0.0, 1.0);
    let inv = 1.0 - a;
    fb.color[idx] = [
        (dst[0] as f32 * inv + rgb[0] as f32 * a) as u8,
        (dst[1] as f32 * inv + rgb[1] as f32 * a) as u8,
        (dst[2] as f32 * inv + rgb[2] as f32 * a) as u8,
    ];
}

fn fill_rect(fb: &mut Framebuffer, x0: i32, y0: i32, w: i32, h: i32, rgb: [u8; 3], alpha: f32) {
    for y in y0..(y0 + h) {
        for x in x0..(x0 + w) {
            blend_px(fb, x, y, rgb, alpha);
        }
    }
}

fn stroke_rect(fb: &mut Framebuffer, x0: i32, y0: i32, w: i32, h: i32, rgb: [u8; 3]) {
    let x1 = x0 + w - 1;
    let y1 = y0 + h - 1;
    fb.draw_line_2d(x0, y0, x1, y0, rgb);
    fb.draw_line_2d(x0, y1, x1, y1, rgb);
    fb.draw_line_2d(x0, y0, x0, y1, rgb);
    fb.draw_line_2d(x1, y0, x1, y1, rgb);
}

fn draw_ring_2d(fb: &mut Framebuffer, cx: i32, cy: i32, r: i32, thickness: i32, rgb: [u8; 3], alpha: f32) {
    let r_out = (r + thickness).max(1);
    let r_in = (r - thickness).max(0);
    let ro2 = r_out * r_out;
    let ri2 = r_in * r_in;
    for dy in -r_out..=r_out {
        for dx in -r_out..=r_out {
            let d2 = dx * dx + dy * dy;
            if d2 <= ro2 && d2 >= ri2 {
                blend_px(fb, cx + dx, cy + dy, rgb, alpha);
            }
        }
    }
}

fn draw_line_alpha(fb: &mut Framebuffer, mut x0: i32, mut y0: i32, x1: i32, y1: i32, rgb: [u8; 3], alpha: f32) {
    let dx = (x1 - x0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let dy = -(y1 - y0).abs();
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx + dy;
    loop {
        blend_px(fb, x0, y0, rgb, alpha);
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

fn draw_text_scaled(fb: &mut Framebuffer, mut x: i32, y: i32, text: &str, scale: i32, rgb: [u8; 3]) {
    let sc = scale.max(1);
    for ch in text.chars() {
        let g = glyph_ascii_5x7(ch);
        for (row, &bits) in g.iter().enumerate() {
            for col in 0..5 {
                if (bits >> (4 - col)) & 1 != 0 {
                    for sy in 0..sc {
                        for sx in 0..sc {
                            let px = x + (col as i32) * sc + sx;
                            let py = y + (row as i32) * sc + sy;
                            if px >= 0 && py >= 0 && (px as usize) < fb.w && (py as usize) < fb.h {
                                fb.color[(py as usize) * fb.w + (px as usize)] = rgb;
                            }
                        }
                    }
                }
            }
        }
        x += 6 * sc;
    }
}

fn text_width(text: &str, scale: i32) -> i32 {
    (text.chars().count() as i32) * 6 * scale.max(1)
}

/// Select 12 informative keyframe indices capturing t=0, all HIT! impacts, immediate scramble
/// recovery frames, and late-episode stabilization/fall.
fn select_12_keyframes(tel: &BalanceEpisodeTelemetry) -> Vec<usize> {
    let n = tel.frames.len();
    if n == 0 {
        return vec![0; 12];
    }
    if n <= 12 {
        return (0..12).map(|i| (i * (n - 1)) / 11).collect();
    }

    let mut chosen: Vec<usize> = vec![0];
    // Find exact impact frames where `hits` increments
    let mut hit_frames = Vec::new();
    for i in 1..n {
        if tel.frames[i].hits > tel.frames[i - 1].hits {
            hit_frames.push(i);
        }
    }
    for &hf in hit_frames.iter().take(3) {
        chosen.push(hf);
        chosen.push((hf + 5).min(n - 1));  // +0.17s shockwave + mid-scramble
        chosen.push((hf + 12).min(n - 1)); // +0.40s recovery step plant
    }
    // Fill remaining slots evenly up to 12, always including near-end frame
    chosen.push(n - 1);
    chosen.sort_unstable();
    chosen.dedup();
    while chosen.len() < 12 {
        // Split largest temporal gap
        let mut best_gap = 0usize;
        let mut best_mid = 0usize;
        for w in chosen.windows(2) {
            let g = w[1].saturating_sub(w[0]);
            if g > best_gap {
                best_gap = g;
                best_mid = (w[0] + w[1]) / 2;
            }
        }
        if best_gap <= 1 {
            break;
        }
        chosen.push(best_mid);
        chosen.sort_unstable();
        chosen.dedup();
    }
    chosen.truncate(12);
    while chosen.len() < 12 {
        chosen.push(n - 1);
    }
    chosen
}

/// Render a single 3D keyframe tile (`tw x th`, internally `2x2 SSAA`) with numbered L/R
/// footprints on the floor plane, CoM/velocity overlay, shockwave ring on `HIT!`, and HUD chrome.
fn render_keyframe_tile(
    rig: &RigGraph,
    clip: &Clip,
    tel: &BalanceEpisodeTelemetry,
    frame_idx: usize,
    tile_num: usize,
    tw: usize,
    th: usize,
    ss: usize,
) -> Vec<[u8; 3]> {
    let f = &tel.frames[frame_idx.min(tel.frames.len() - 1)];
    let rw = tw * ss;
    let rh = th * ss;

    let mut fb = Framebuffer {
        w: rw,
        h: rh,
        color: vec![BG_DARK; rw * rh],
        depth: vec![f32::INFINITY; rw * rh],
        obj_id: vec![0; rw * rh],
    };

    // Camera tracks CoM smoothly in XY with clean headroom below the top HUD chrome
    let target = Vec3::new(f.com[0], f.com[1], 0.80);
    let view_dir = Vec3::new(0.68, -0.64, 0.42).normalize_or_zero();
    let eye = target + view_dir * 3.80;
    let cam = Camera::look_at(eye, target, Vec3::Z, 36.0, (rw as f64) / (rh as f64));

    // 1. Perspective dark floor grid (0.25 m pitch)
    let gx0 = (f.com[0] / 0.25).floor() as i32 - 10;
    let gy0 = (f.com[1] / 0.25).floor() as i32 - 10;
    for k in 0..=20 {
        let x = ((gx0 + k) as f64) * 0.25;
        let col = if (gx0 + k) % 4 == 0 { GRID_MAJOR } else { GRID_LINE };
        let a = Vec3::new(x, (gy0 as f64) * 0.25, 0.0);
        let b = Vec3::new(x, ((gy0 + 20) as f64) * 0.25, 0.0);
        if let (Some(p0), Some(p1)) = (cam.project(a, rw, rh), cam.project(b, rw, rh)) {
            draw_line_alpha(&mut fb, p0.0 as i32, p0.1 as i32, p1.0 as i32, p1.1 as i32, col, 0.85);
        }
        let y = ((gy0 + k) as f64) * 0.25;
        let col_y = if (gy0 + k) % 4 == 0 { GRID_MAJOR } else { GRID_LINE };
        let c = Vec3::new((gx0 as f64) * 0.25, y, 0.0);
        let d = Vec3::new(((gx0 + 20) as f64) * 0.25, y, 0.0);
        if let (Some(p0), Some(p1)) = (cam.project(c, rw, rh), cam.project(d, rw, rh)) {
            draw_line_alpha(&mut fb, p0.0 as i32, p0.1 as i32, p1.0 as i32, p1.1 as i32, col_y, 0.85);
        }
    }

    // 2. Numbered L/R boot-plant rectangles stamped on the floor plane up to `f.time_s`
    for bp in &tel.boot_plants {
        if bp.time_s > f.time_s + 1e-6 || bp.index == 0 {
            continue;
        }
        let col = if bp.is_right { AMBER } else { CYAN };
        let dim_col = if bp.is_right { AMBER_DIM } else { CYAN_DIM };
        let cy = bp.yaw.cos();
        let sy = bp.yaw.sin();
        let corners_loc = [(-0.085, -0.042), (0.115, -0.042), (0.115, 0.042), (-0.085, 0.042)];
        let mut proj = Vec::with_capacity(4);
        for &(lx, ly) in &corners_loc {
            let wx = bp.pos_xy[0] + lx * cy - ly * sy;
            let wy = bp.pos_xy[1] + lx * sy + ly * cy;
            if let Some(sp) = cam.project(Vec3::new(wx, wy, 0.004), rw, rh) {
                proj.push((sp.0 as i32, sp.1 as i32));
            }
        }
        if proj.len() == 4 {
            for e in 0..4 {
                let (x0, y0) = proj[e];
                let (x1, y1) = proj[(e + 1) % 4];
                fb.draw_thick_line_2d(x0, y0, x1, y1, (ss as i32).max(1), dim_col);
            }
            if let Some(sc) = cam.project(Vec3::new(bp.pos_xy[0], bp.pos_xy[1], 0.006), rw, rh) {
                let num = format!("{}", bp.index);
                draw_text_scaled(
                    &mut fb,
                    sc.0 as i32 - text_width(&num, ss as i32) / 2,
                    sc.1 as i32 - 3 * (ss as i32),
                    &num,
                    ss as i32,
                    col,
                );
            }
        }
    }

    // 3. Active stance foot contact rings projected on floor
    let draw_foot_ring = |fb: &mut Framebuffer, foot: [f64; 3], col: [u8; 3]| {
        let mut pts = Vec::new();
        for k in 0..24 {
            let a = (k as f64) * 2.0 * PI / 24.0;
            let p = Vec3::new(foot[0] + 0.125 * a.cos(), foot[1] + 0.125 * a.sin(), 0.008);
            if let Some(sp) = cam.project(p, rw, rh) {
                pts.push((sp.0 as i32, sp.1 as i32));
            }
        }
        if pts.len() == 24 {
            for k in 0..24 {
                let (x0, y0) = pts[k];
                let (x1, y1) = pts[(k + 1) % 24];
                fb.draw_thick_line_2d(x0, y0, x1, y1, ss as i32, col);
            }
        }
    };
    if f.contacts[0] || f.contacts[2] {
        draw_foot_ring(&mut fb, f.left_foot, CYAN);
    }
    if f.contacts[1] || f.contacts[3] {
        draw_foot_ring(&mut fb, f.right_foot, AMBER);
    }

    // 4. Feet midpoint `x`, CoM ground projection (magenta), and CoM velocity arrow (red)
    if let Some(smid) = cam.project(Vec3::new(f.feet_mid[0], f.feet_mid[1], 0.01), rw, rh) {
        let cx = smid.0 as i32;
        let cy = smid.1 as i32;
        let r = (4 * ss) as i32;
        fb.draw_thick_line_2d(cx - r, cy - r, cx + r, cy + r, (ss as i32).max(1), WHITE_HI);
        fb.draw_thick_line_2d(cx - r, cy + r, cx + r, cy - r, (ss as i32).max(1), WHITE_HI);
    }
    if let Some(scom) = cam.project(Vec3::new(f.com[0], f.com[1], 0.012), rw, rh) {
        fb.draw_circle_2d(scom.0 as i32, scom.1 as i32, (4 * ss) as i32, MAGENTA);
        let vscale = 0.24;
        let tip = Vec3::new(f.com[0] + f.com_vel[0] * vscale, f.com[1] + f.com_vel[1] * vscale, 0.012);
        if let Some(stip) = cam.project(tip, rw, rh) {
            fb.draw_thick_line_2d(
                scom.0 as i32,
                scom.1 as i32,
                stip.0 as i32,
                stip.1 as i32,
                (ss as i32).max(1),
                RED_HIT,
            );
            fb.draw_circle_2d(stip.0 as i32, stip.1 as i32, (2 * ss) as i32, RED_HIT);
        }
    }

    // 5. Rasterize 14-link articulated humanoid (red flash on torso/pelvis at peak HIT!)
    let poses = clip.sample_all_links(rig, f.time_s);
    let flash_body = f.hit_flash > 0.65;
    for (li, link) in rig.links.iter().enumerate() {
        if let Some(ref mesh) = link.mesh {
            let tint_red = flash_body
                && matches!(link.name.as_str(), "pelvis" | "torso" | "upper_arm_L" | "upper_arm_R");
            fb.draw_mesh(mesh, &poses[li], &cam, (li + 1) as u16, tint_red);
        }
    }
    fb.apply_silhouettes();

    // 6. Expanding shockwave ring around torso during HIT! impulse
    if f.hit_flash > 0.08 {
        if let Some(sh) = cam.project(Vec3::new(f.hit_world[0], f.hit_world[1], f.hit_world[2]), rw, rh) {
            let progress = 1.0 - f.hit_flash; // 0 at impact -> 1 when faded
            let ring_r = ((22.0 + 96.0 * progress) * (ss as f64)) as i32;
            let ring_col = if f.hit_flash > 0.65 { [248, 224, 104] } else { [152, 146, 128] };
            let alpha = (f.hit_flash as f32 * 0.90).clamp(0.18, 0.92);
            draw_ring_2d(&mut fb, sh.0 as i32, sh.1 as i32, ring_r, (2 * ss) as i32, ring_col, alpha);
        }
    }

    // Downsample 2x2 SSAA -> crisp 1x tile
    let tile_rgb = fb.downsample_box(ss);
    let mut out = Framebuffer {
        w: tw,
        h: th,
        color: tile_rgb,
        depth: Vec::new(),
        obj_id: Vec::new(),
    };

    // 7. Crisp 1x HUD chrome (matching diagnostic telemetry style)
    let title_line = format!("{} ({:.2}X)", tel.label.to_uppercase(), tel.shove_scale);
    draw_text_scaled(&mut out, 10, 10, &title_line, 1, WHITE_HI);
    let stats_line = format!(
        "T={:.2}S HITS={} STEPS={} FT={:.2} RT={:.2} PZ={:.2}",
        f.time_s, f.hits, f.steps, f.foot_travel_m, f.root_travel_m, f.pz
    );
    draw_text_scaled(&mut out, 10, 23, &stats_line, 1, TEXT_MID);

    // Top-right FL FR HL HR contact chips
    let chip_labels = ["FL", "FR", "HL", "HR"];
    let chip_cols = [CYAN, AMBER, CYAN, AMBER];
    let chip_w = 24i32;
    let chip_h = 14i32;
    let mut cx = (tw as i32) - 10 - 4 * (chip_w + 4);
    for ci in 0..4 {
        let on = f.contacts[ci];
        let bg = if on { chip_cols[ci] } else { CHIP_OFF };
        let fg = if on { [10, 12, 16] } else { TEXT_DIM };
        fill_rect(&mut out, cx, 8, chip_w, chip_h, bg, 1.0);
        stroke_rect(&mut out, cx, 8, chip_w, chip_h, if on { bg } else { BORDER_NORMAL });
        draw_text_scaled(&mut out, cx + 6, 12, chip_labels[ci], 1, fg);
        cx += chip_w + 4;
    }

    // Bold red HIT! badge on impact frames
    if f.hit_flash > 0.15 {
        let bw = 62;
        let bh = 24;
        let bx = (tw as i32) - bw - 10;
        let by = 36;
        fill_rect(&mut out, bx, by, bw, bh, RED_HIT, 0.94);
        draw_text_scaled(&mut out, bx + 8, by + 5, "HIT!", 2, WHITE_HI);
    }

    // Bottom-right frame badge `#1 .. #12`
    let fnum = format!("#{}", tile_num);
    let fw = text_width(&fnum, 1) + 10;
    fill_rect(&mut out, (tw as i32) - fw - 6, (th as i32) - 20, fw, 15, [28, 32, 42], 0.9);
    draw_text_scaled(&mut out, (tw as i32) - fw - 1, (th as i32) - 16, &fnum, 1, WHITE_HI);

    // Tile border (crimson on HIT!, crisp slate normally)
    let border = if f.hit_flash > 0.15 { RED_HIT } else { BORDER_NORMAL };
    stroke_rect(&mut out, 0, 0, tw as i32, th as i32, border);
    if f.hit_flash > 0.15 {
        stroke_rect(&mut out, 1, 1, (tw as i32) - 2, (th as i32) - 2, border);
    }

    out.color
}

/// Render one top-down CoM & numbered-footplant trajectory plot (`tw x th`).
fn render_trajectory_panel(tel: &BalanceEpisodeTelemetry, tw: usize, th: usize) -> Vec<[u8; 3]> {
    let mut fb = Framebuffer {
        w: tw,
        h: th,
        color: vec![BG_DARK; tw * th],
        depth: Vec::new(),
        obj_id: Vec::new(),
    };

    // Header: scenario name + UP @ ... / FELL @ ... + hits/steps
    let hdr = format!("{} ({:.2}X)", tel.label.to_uppercase(), tel.shove_scale);
    draw_text_scaled(&mut fb, 12, 10, &hdr, 1, WHITE_HI);
    let status = if tel.survived {
        format!("UP @ {:.2}S", tel.end_time_s)
    } else {
        format!("FELL @ {:.2}S", tel.end_time_s)
    };
    draw_text_scaled(&mut fb, 12, 23, &status, 1, if tel.survived { GREEN_UP } else { RED_HIT });
    let right_stat = format!("HITS {}  STEPS {}", tel.total_hits, tel.total_steps);
    draw_text_scaled(&mut fb, (tw as i32) - text_width(&right_stat, 1) - 12, 23, &right_stat, 1, TEXT_MID);

    // Plot box
    let px0 = 24i32;
    let py0 = 42i32;
    let pw = (tw as i32) - 48;
    let ph = (th as i32) - 70;
    fill_rect(&mut fb, px0, py0, pw, ph, [8, 10, 14], 1.0);
    stroke_rect(&mut fb, px0, py0, pw, ph, BORDER_NORMAL);

    // Compute world XY bounds centered on trajectory with minimum 2.4 m span (0.5 m grid ticks)
    let mut min_x = -0.6f64;
    let mut max_x = 0.6f64;
    let mut min_y = -0.6f64;
    let mut max_y = 0.6f64;
    for fr in &tel.frames {
        min_x = min_x.min(fr.com[0] - 0.35);
        max_x = max_x.max(fr.com[0] + 0.35);
        min_y = min_y.min(fr.com[1] - 0.35);
        max_y = max_y.max(fr.com[1] + 0.35);
    }
    for bp in &tel.boot_plants {
        min_x = min_x.min(bp.pos_xy[0] - 0.25);
        max_x = max_x.max(bp.pos_xy[0] + 0.25);
        min_y = min_y.min(bp.pos_xy[1] - 0.25);
        max_y = max_y.max(bp.pos_xy[1] + 0.25);
    }
    let cx_w = 0.5 * (min_x + max_x);
    let cy_w = 0.5 * (min_y + max_y);
    let span = (max_x - min_x).max(max_y - min_y).max(2.4);
    let scale = (pw.min(ph) as f64) * 0.88 / span;
    let to_px = |wx: f64, wy: f64| -> (i32, i32) {
        let sx = (px0 as f64 + pw as f64 * 0.5 + (wx - cx_w) * scale).round() as i32;
        let sy = (py0 as f64 + ph as f64 * 0.5 - (wy - cy_w) * scale).round() as i32;
        (sx, sy)
    };

    // 0.5 m top-down grid
    let gx_lo = ((cx_w - span) / 0.5).floor() as i32;
    let gx_hi = ((cx_w + span) / 0.5).ceil() as i32;
    let gy_lo = ((cy_w - span) / 0.5).floor() as i32;
    let gy_hi = ((cy_w + span) / 0.5).ceil() as i32;
    for gx in gx_lo..=gx_hi {
        let (sx, _) = to_px(gx as f64 * 0.5, cy_w);
        if sx > px0 && sx < px0 + pw {
            draw_line_alpha(&mut fb, sx, py0 + 1, sx, py0 + ph - 2, if gx == 0 { GRID_MAJOR } else { GRID_LINE }, 0.8);
        }
    }
    for gy in gy_lo..=gy_hi {
        let (_, sy) = to_px(cx_w, gy as f64 * 0.5);
        if sy > py0 && sy < py0 + ph {
            draw_line_alpha(&mut fb, px0 + 1, sy, px0 + pw - 2, sy, if gy == 0 { GRID_MAJOR } else { GRID_LINE }, 0.8);
        }
    }

    // Numbered L/R boot-plant footprints
    for bp in &tel.boot_plants {
        if bp.index == 0 {
            continue;
        }
        let (sx, sy) = to_px(bp.pos_xy[0], bp.pos_xy[1]);
        if sx <= px0 + 4 || sx >= px0 + pw - 4 || sy <= py0 + 4 || sy >= py0 + ph - 4 {
            continue;
        }
        let col = if bp.is_right { AMBER } else { CYAN };
        stroke_rect(&mut fb, sx - 5, sy - 3, 10, 6, col);
        let num = format!("{}", bp.index);
        draw_text_scaled(&mut fb, sx + 6, sy - 3, &num, 1, col);
    }

    // Magenta CoM trajectory curve
    for w in tel.frames.windows(2) {
        let (x0, y0) = to_px(w[0].com[0], w[0].com[1]);
        let (x1, y1) = to_px(w[1].com[0], w[1].com[1]);
        fb.draw_thick_line_2d(x0, y0, x1, y1, 1, MAGENTA);
    }
    // Start (green) and end (white/red) CoM markers
    if let Some(first) = tel.frames.first() {
        let (sx, sy) = to_px(first.com[0], first.com[1]);
        fb.draw_circle_2d(sx, sy, 4, GREEN_UP);
    }
    if let Some(last) = tel.frames.last() {
        let (sx, sy) = to_px(last.com[0], last.com[1]);
        fb.draw_circle_2d(sx, sy, 4, if tel.survived { WHITE_HI } else { RED_HIT });
    }

    // Bottom footer telemetry
    let foot = format!(
        "FOOT={:.2}M  ROOT={:.2}M  GRID=0.5M",
        tel.total_foot_travel_m, tel.total_root_travel_m
    );
    draw_text_scaled(&mut fb, 12, (th as i32) - 18, &foot, 1, TEXT_DIM);
    stroke_rect(&mut fb, 0, 0, tw as i32, th as i32, BORDER_NORMAL);

    fb.color
}

/// Render the full 12-Keyframe + 4-Trajectory diagnostic PNG (`1920x1540` pure-Rust 2x2 SSAA).
pub fn render_balance_telemetry_sheet_png(
    rig: &RigGraph,
    primary_clip: &Clip,
    primary_tel: &BalanceEpisodeTelemetry,
    bottom_scenarios: &[BalanceEpisodeTelemetry],
) -> Vec<u8> {
    let cols = 4usize;
    let rows_3d = 3usize;
    let tw = 480usize;
    let th_3d = 370usize;
    let th_traj = 380usize;
    let header_h = 46usize;

    let total_w = cols * tw;
    let total_h = header_h + rows_3d * th_3d + th_traj;

    let mut fb_all = Framebuffer {
        w: total_w,
        h: total_h,
        color: vec![[7, 9, 13]; total_w * total_h],
        depth: Vec::new(),
        obj_id: Vec::new(),
    };

    // Header banner
    let main_title = format!(
        "FOOT-SCRAMBLING BALANCE - {} (S{}, {:.2}X) - 12 KEY FRAMES",
        primary_tel.label.to_uppercase(),
        primary_tel.seed,
        primary_tel.shove_scale
    );
    draw_text_scaled(&mut fb_all, 16, 16, &main_title, 2, WHITE_HI);
    let legend = "CYAN/AMBER=L/R BOOT PLANTS  MAGENTA=COM  X=FEET MID  RED=COM VEL";
    draw_text_scaled(
        &mut fb_all,
        (total_w as i32) - text_width(legend, 1) - 16,
        20,
        legend,
        1,
        TEXT_MID,
    );

    // 12 key frames (3x4)
    let key_indices = select_12_keyframes(primary_tel);
    for (ti, &fi) in key_indices.iter().enumerate() {
        let tile = render_keyframe_tile(rig, primary_clip, primary_tel, fi, ti + 1, tw, th_3d, 2);
        let ox = (ti % cols) * tw;
        let oy = header_h + (ti / cols) * th_3d;
        for y in 0..th_3d {
            let src_row = y * tw;
            let dst_row = (oy + y) * total_w + ox;
            fb_all.color[dst_row..(dst_row + tw)].copy_from_slice(&tile[src_row..(src_row + tw)]);
        }
    }

    // Bottom row: 4 top-down CoM & footprint trajectory panels
    for ci in 0..4 {
        let tel = bottom_scenarios.get(ci).unwrap_or(primary_tel);
        let panel = render_trajectory_panel(tel, tw, th_traj);
        let ox = ci * tw;
        let oy = header_h + rows_3d * th_3d;
        for y in 0..th_traj {
            let src_row = y * tw;
            let dst_row = (oy + y) * total_w + ox;
            fb_all.color[dst_row..(dst_row + tw)].copy_from_slice(&panel[src_row..(src_row + tw)]);
        }
    }

    let mut rgb = Vec::with_capacity(total_w * total_h * 3);
    for px in &fb_all.color {
        rgb.push(px[0]);
        rgb.push(px[1]);
        rgb.push(px[2]);
    }
    encode_rgb_png(total_w as u32, total_h as u32, &rgb)
}

/// Render a 1920x1540 2x2-SSAA diagnostic RL telemetry sheet for **any** generic articulated rig
/// (Forma robot arm, quadruped, mechanism): 12 isometric key frames + 4 top-down XY workspace plots.
pub fn render_rig_telemetry_sheet_png(
    rig: &RigGraph,
    clip: &Clip,
    primary_tel: &RigEpisodeTelemetry,
    bottom_scenarios: &[RigEpisodeTelemetry],
) -> Vec<u8> {
    let cols = 4usize;
    let rows_3d = 3usize;
    let tw = 480usize;
    let th_3d = 360usize;
    let th_traj = 360usize;
    let header_h = 100usize;
    let total_w = cols * tw;
    let total_h = header_h + rows_3d * th_3d + th_traj;

    let mut fb_all = Framebuffer::new(total_w, total_h);
    fb_all.color.fill(BG_DARK);

    // Header banner
    let header_title = format!(
        "GENERIC RIG RL - {} ({}) - 12 KEY FRAMES",
        primary_tel.rig_name.to_uppercase(),
        primary_tel.label.to_uppercase()
    );
    draw_text_scaled(&mut fb_all, 18, 22, &header_title, 2, WHITE_HI);
    let legend = "CYAN=EE TRAIL  AMBER=TARGET  GREEN=REACHED  MAGENTA=BLEND SEAM";
    draw_text_scaled(&mut fb_all, 18, 62, legend, 1, TEXT_MID);
    let summary = format!(
        "WP={}/{}  MIN_CLR={:.1}CM  FINAL_ERR={:.1}CM  COL={}",
        primary_tel.waypoints_reached,
        primary_tel.waypoints.len(),
        primary_tel.min_clearance_overall_m * 100.0,
        primary_tel.final_err_m * 100.0,
        primary_tel.collisions
    );
    let sw = text_width(&summary, 2);
    let sum_col = if primary_tel.collisions == 0 { GREEN_UP } else { RED_HIT };
    draw_text_scaled(&mut fb_all, (total_w as i32 - sw - 20).max(18), 32, &summary, 2, sum_col);
    for x in 0..total_w {
        fb_all.color[(header_h - 2) * total_w + x] = BORDER_NORMAL;
    }

    // Compute stable workspace bounding sphere across clip
    let mut bmin = Vec3::splat(1e9);
    let mut bmax = Vec3::splat(-1e9);
    for sample_i in 0..8 {
        let t = clip.duration * (sample_i as f64 / 7.0);
        let poses = clip.sample_all_links(rig, t);
        for (li, link) in rig.links.iter().enumerate() {
            if let Some(ref m) = link.mesh {
                for &p in &m.positions {
                    let wp = poses[li].transform_point(p);
                    bmin = bmin.min(wp);
                    bmax = bmax.max(wp);
                }
            }
        }
    }
    for wp in &primary_tel.waypoints {
        let v = Vec3::from_array(*wp);
        bmin = bmin.min(v);
        bmax = bmax.max(v);
    }
    if bmin.x > bmax.x {
        bmin = Vec3::new(-0.4, -0.4, 0.0);
        bmax = Vec3::new(0.4, 0.4, 0.6);
    }
    let center = (bmin + bmax) * 0.5;
    let radius = ((bmax - bmin).length() * 0.5).max(0.25);

    // Pick 12 evenly spaced telemetry indices
    let n_tel = primary_tel.frames.len().max(1);
    let mut key_indices = Vec::with_capacity(12);
    for k in 0..12 {
        let idx = ((k as f64 / 11.0) * (n_tel.saturating_sub(1) as f64)).round() as usize;
        key_indices.push(idx.min(n_tel - 1));
    }

    for (ti, &fi) in key_indices.iter().enumerate() {
        let tile = render_rig_tile(rig, clip, primary_tel, fi, ti + 1, tw, th_3d, center, radius);
        let ox = (ti % cols) * tw;
        let oy = header_h + (ti / cols) * th_3d;
        for y in 0..th_3d {
            let src_row = y * tw;
            let dst_row = (oy + y) * total_w + ox;
            fb_all.color[dst_row..(dst_row + tw)].copy_from_slice(&tile[src_row..(src_row + tw)]);
        }
    }

    for ci in 0..4 {
        let tel = bottom_scenarios.get(ci).unwrap_or(primary_tel);
        let panel = render_rig_trajectory_panel(rig, tel, tw, th_traj);
        let ox = ci * tw;
        let oy = header_h + rows_3d * th_3d;
        for y in 0..th_traj {
            let src_row = y * tw;
            let dst_row = (oy + y) * total_w + ox;
            fb_all.color[dst_row..(dst_row + tw)].copy_from_slice(&panel[src_row..(src_row + tw)]);
        }
    }

    let mut rgb = Vec::with_capacity(total_w * total_h * 3);
    for px in &fb_all.color {
        rgb.push(px[0]);
        rgb.push(px[1]);
        rgb.push(px[2]);
    }
    encode_rgb_png(total_w as u32, total_h as u32, &rgb)
}

fn render_rig_tile(
    rig: &RigGraph,
    clip: &Clip,
    tel: &RigEpisodeTelemetry,
    frame_idx: usize,
    tile_num: usize,
    tw: usize,
    th: usize,
    center: Vec3,
    radius: f64,
) -> Vec<[u8; 3]> {
    let ss = 2usize;
    let rw = tw * ss;
    let rh = th * ss;
    let mut fb = Framebuffer::new(rw, rh);
    fb.color.fill(BG_DARK);

    let f = &tel.frames[frame_idx.min(tel.frames.len().saturating_sub(1))];
    let eye = center + Vec3::new(radius * 2.15, -radius * 2.05, radius * 1.45);
    let cam = Camera::look_at(
        eye,
        center - Vec3::new(0.0, 0.0, radius * 0.08),
        Vec3::Z,
        36.0,
        rw as f64 / rh as f64,
    );

    // Floor grid around rig center
    let step = (radius * 0.35).clamp(0.10, 0.50);
    let gx0 = (center.x / step).floor() as i32;
    let gy0 = (center.y / step).floor() as i32;
    let half_n = 7i32;
    for i in -half_n..=half_n {
        let x = (gx0 + i) as f64 * step;
        let y_a = (gy0 - half_n) as f64 * step;
        let y_b = (gy0 + half_n) as f64 * step;
        let col = if i % 2 == 0 { GRID_MAJOR } else { GRID_LINE };
        if let (Some(p0), Some(p1)) = (cam.project(Vec3::new(x, y_a, 0.0), rw, rh), cam.project(Vec3::new(x, y_b, 0.0), rw, rh)) {
            draw_line_alpha(&mut fb, p0.0 as i32, p0.1 as i32, p1.0 as i32, p1.1 as i32, col, 0.80);
        }
        let y = (gy0 + i) as f64 * step;
        let x_a = (gx0 - half_n) as f64 * step;
        let x_b = (gx0 + half_n) as f64 * step;
        if let (Some(p0), Some(p1)) = (cam.project(Vec3::new(x_a, y, 0.0), rw, rh), cam.project(Vec3::new(x_b, y, 0.0), rw, rh)) {
            draw_line_alpha(&mut fb, p0.0 as i32, p0.1 as i32, p1.0 as i32, p1.1 as i32, col, 0.80);
        }
    }

    // End-effector 3D trail up to `frame_idx`
    let blend_t = tel.blend_time_s.unwrap_or(-1.0);
    for i in 1..=frame_idx.min(tel.frames.len().saturating_sub(1)) {
        let p_a = Vec3::from_array(tel.frames[i - 1].ee_pos);
        let p_b = Vec3::from_array(tel.frames[i].ee_pos);
        let col = if blend_t > 0.0 && (tel.frames[i].time_s - blend_t).abs() < 0.25 {
            MAGENTA
        } else {
            CYAN
        };
        if let (Some(s0), Some(s1)) = (cam.project(p_a, rw, rh), cam.project(p_b, rw, rh)) {
            fb.draw_thick_line_2d(s0.0 as i32, s0.1 as i32, s1.0 as i32, s1.1 as i32, ss as i32, col);
        }
    }

    // Draw all rig meshes at `f.time_s`
    let poses = clip.sample_all_links(rig, f.time_s);
    for (li, link) in rig.links.iter().enumerate() {
        if let Some(ref mesh) = link.mesh {
            let tint_red = f.min_clearance_m < 0.0 && !link.is_static;
            fb.draw_mesh(mesh, &poses[li], &cam, (li + 1) as u16, tint_red);
        }
    }
    fb.apply_silhouettes();

    // Target 3D crosshair & ring + error line from EE tip
    let tgt = Vec3::from_array(f.target_pos);
    let ee = Vec3::from_array(f.ee_pos);
    let reached_now = f.err_m < 0.045;
    let tgt_col = if reached_now { GREEN_UP } else { AMBER };
    if let (Some(st), Some(se)) = (cam.project(tgt, rw, rh), cam.project(ee, rw, rh)) {
        draw_line_alpha(&mut fb, se.0 as i32, se.1 as i32, st.0 as i32, st.1 as i32, tgt_col, 0.85);
        draw_ring_2d(&mut fb, st.0 as i32, st.1 as i32, (12 * ss) as i32, (2 * ss) as i32, tgt_col, 0.95);
        fb.draw_circle_2d(st.0 as i32, st.1 as i32, (3 * ss) as i32, WHITE_HI);
        fb.draw_circle_2d(se.0 as i32, se.1 as i32, (4 * ss) as i32, CYAN);
    }

    let tile_rgb = fb.downsample_box(ss);
    let mut out = Framebuffer {
        w: tw,
        h: th,
        color: tile_rgb,
        depth: Vec::new(),
        obj_id: Vec::new(),
    };

    let title = format!("{} WP={}/{}", tel.label.to_uppercase(), f.waypoint_idx + 1, tel.waypoints.len().max(1));
    draw_text_scaled(&mut out, 10, 10, &title, 1, WHITE_HI);
    let stats = format!(
        "T={:.2}S ERR={:.1}CM CLR={:.1}CM",
        f.time_s,
        f.err_m * 100.0,
        f.min_clearance_m * 100.0
    );
    draw_text_scaled(&mut out, 10, 24, &stats, 1, TEXT_MID);

    // Status pill top-right
    let (badge_txt, badge_bg) = if f.min_clearance_m < 0.0 {
        ("COLLIDE", RED_HIT)
    } else if blend_t > 0.0 && (f.time_s - blend_t).abs() < 0.25 {
        ("BLEND", MAGENTA)
    } else if reached_now {
        ("LOCKED", GREEN_UP)
    } else {
        ("SEEK", AMBER)
    };
    let bw = text_width(badge_txt, 1) + 12;
    fill_rect(&mut out, tw as i32 - bw - 10, 8, bw, 16, badge_bg, 0.92);
    draw_text_scaled(&mut out, tw as i32 - bw - 4, 12, badge_txt, 1, [12, 14, 18]);

    // Tile index bottom-right
    let idx_str = format!("#{tile_num}");
    let iw = text_width(&idx_str, 1) + 10;
    fill_rect(&mut out, tw as i32 - iw - 8, th as i32 - 22, iw, 16, CHIP_OFF, 0.88);
    draw_text_scaled(&mut out, tw as i32 - iw - 3, th as i32 - 18, &idx_str, 1, TEXT_MID);

    stroke_rect(&mut out, 0, 0, tw as i32, th as i32, BORDER_NORMAL);
    out.color
}

fn render_rig_trajectory_panel(
    rig: &RigGraph,
    tel: &RigEpisodeTelemetry,
    pw: usize,
    ph: usize,
) -> Vec<[u8; 3]> {
    let mut fb = Framebuffer::new(pw, ph);
    fb.color.fill(BG_DARK);

    let title = format!("{} (S{})", tel.label.to_uppercase(), tel.seed);
    draw_text_scaled(&mut fb, 12, 10, &title, 1, WHITE_HI);
    let status = format!("WP {}/{}  ERR {:.1}CM", tel.waypoints_reached, tel.waypoints.len(), tel.final_err_m * 100.0);
    let st_col = if tel.collisions == 0 && tel.waypoints_reached > 0 { GREEN_UP } else { AMBER };
    draw_text_scaled(&mut fb, 12, 24, &status, 1, st_col);

    // XY bounds from EE path, waypoints, and static obstacle links
    let mut min_x = -0.35f64;
    let mut max_x = 0.35f64;
    let mut min_y = -0.35f64;
    let mut max_y = 0.35f64;
    for f in &tel.frames {
        min_x = min_x.min(f.ee_pos[0]);
        max_x = max_x.max(f.ee_pos[0]);
        min_y = min_y.min(f.ee_pos[1]);
        max_y = max_y.max(f.ee_pos[1]);
    }
    for wp in &tel.waypoints {
        min_x = min_x.min(wp[0]);
        max_x = max_x.max(wp[0]);
        min_y = min_y.min(wp[1]);
        max_y = max_y.max(wp[1]);
    }
    let span = (max_x - min_x).max(max_y - min_y).max(0.5) * 1.25;
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);
    let plot_x0 = 24.0;
    let plot_y0 = 46.0;
    let plot_w = (pw as f64) - 48.0;
    let plot_h = (ph as f64) - 76.0;
    let scale = plot_w.min(plot_h) / span;
    let map_xy = |wx: f64, wy: f64| -> (i32, i32) {
        let sx = plot_x0 + plot_w * 0.5 + (wx - cx) * scale;
        let sy = plot_y0 + plot_h * 0.5 - (wy - cy) * scale;
        (sx as i32, sy as i32)
    };

    // Grid
    for g in -4..=4 {
        let v = g as f64 * 0.15;
        let (x0, y0) = map_xy(cx + v, cy - span * 0.45);
        let (x1, y1) = map_xy(cx + v, cy + span * 0.45);
        draw_line_alpha(&mut fb, x0, y0, x1, y1, GRID_LINE, 0.7);
        let (x0, y0) = map_xy(cx - span * 0.45, cy + v);
        let (x1, y1) = map_xy(cx + span * 0.45, cy + v);
        draw_line_alpha(&mut fb, x0, y0, x1, y1, GRID_LINE, 0.7);
    }

    // Draw static obstacle footprints (including Fixed-joint non-root obstacles)
    for (li, link) in rig.links.iter().enumerate() {
        let fixed_to_root = rig.joints.iter().any(|j| {
            j.child.0 == li
                && matches!(j.kind, bonedry_core::JointKind::Fixed)
                && (j.parent == rig.root || rig.links[j.parent.0].is_static)
        });
        if li != rig.root.0 && (link.is_static || fixed_to_root) {
            let p = link.rest_world.transform_point(link.inertial.com_local);
            let (sx, sy) = map_xy(p.x, p.y);
            let r_world = link
                .mesh
                .as_ref()
                .map(|m| {
                    let a = m.aabb();
                    0.5 * (a.max.x - a.min.x).max(a.max.y - a.min.y)
                })
                .unwrap_or(0.05);
            let r_px = (r_world * scale).clamp(6.0, 28.0) as i32;
            fill_rect(&mut fb, sx - r_px, sy - r_px, r_px * 2, r_px * 2, RED_HIT, 0.55);
            stroke_rect(&mut fb, sx - r_px, sy - r_px, r_px * 2, r_px * 2, RED_HIT);
        }
    }

    // Draw EE path
    for i in 1..tel.frames.len() {
        let (x0, y0) = map_xy(tel.frames[i - 1].ee_pos[0], tel.frames[i - 1].ee_pos[1]);
        let (x1, y1) = map_xy(tel.frames[i].ee_pos[0], tel.frames[i].ee_pos[1]);
        fb.draw_thick_line_2d(x0, y0, x1, y1, 2, CYAN);
    }

    // Draw waypoints
    for (wi, wp) in tel.waypoints.iter().enumerate() {
        let (sx, sy) = map_xy(wp[0], wp[1]);
        draw_ring_2d(&mut fb, sx, sy, 8, 2, AMBER, 0.95);
        let lbl = format!("{}", wi + 1);
        draw_text_scaled(&mut fb, sx + 10, sy - 4, &lbl, 1, AMBER);
    }

    let foot = format!("MIN_CLR {:.1}CM  COL {}", tel.min_clearance_overall_m * 100.0, tel.collisions);
    draw_text_scaled(&mut fb, 12, ph as i32 - 18, &foot, 1, TEXT_DIM);
    stroke_rect(&mut fb, 0, 0, pw as i32, ph as i32, BORDER_NORMAL);
    fb.color
}

fn glyph_ascii_5x7(c: char) -> [u8; 7] {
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
        'A' => [0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'B' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110],
        'C' => [0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110],
        'D' => [0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100],
        'E' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111],
        'F' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000],
        'G' => [0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110],
        'H' => [0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'I' => [0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        'J' => [0b00111, 0b00010, 0b00010, 0b00010, 0b10010, 0b10010, 0b01100],
        'K' => [0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001],
        'L' => [0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111],
        'M' => [0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001],
        'N' => [0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001],
        'O' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'P' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000],
        'Q' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101],
        'R' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001],
        'S' => [0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110],
        'T' => [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        'U' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'V' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100],
        'W' => [0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001],
        'X' => [0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001],
        'Y' => [0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100],
        'Z' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111],
        '.' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100],
        ',' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b00100, 0b01000],
        ':' => [0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000],
        '-' => [0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000],
        '+' => [0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000],
        '=' => [0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000],
        '/' => [0b00001, 0b00010, 0b00100, 0b00100, 0b01000, 0b10000, 0b00000],
        '(' => [0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010],
        ')' => [0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000],
        '#' => [0b01010, 0b11111, 0b01010, 0b01010, 0b11111, 0b01010, 0b00000],
        '!' => [0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00000, 0b00100],
        '@' => [0b01110, 0b10001, 0b10111, 0b10101, 0b10110, 0b10000, 0b01110],
        '>' => [0b10000, 0b01000, 0b00100, 0b00010, 0b00100, 0b01000, 0b10000],
        '_' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111],
        ' ' => [0; 7],
        _ => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000],
    }
}
