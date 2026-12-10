//! Zero-GPU 8-Frame (4x2) 2D Orthographic Contact-Sheet PNG Renderer.

use crate::contact_sheet::ContactSheetConfig;
use crate::d2::raster2d::{
    collect_hits_at_time_2d, compute_framing_aabb_2d, render_gamedev_overlays_2d,
    render_rig_frame_2d, sample_cloth_verts_2d, Canvas2D, Frame2DRenderOpts, OrthoCamera2D,
};
use crate::png::encode_rgb_png;
use bonedry_core::{Clip2D, LintReport, Rig2D};

/// Render an 8-frame (4x2) 2D orthographic contact-sheet PNG evenly sampled across `[0, duration]`.
#[must_use]
pub fn render_contact_sheet_2d_png(
    rig: &Rig2D,
    clip: Option<&Clip2D>,
    lint: Option<&LintReport>,
    cfg: &ContactSheetConfig,
) -> Vec<u8> {
    let n_tiles = cfg.cols * cfg.rows;
    let total_w = cfg.cols * cfg.tile_width;
    let total_h = cfg.rows * cfg.tile_height;
    let mut sheet_rgb = vec![226u8; total_w * total_h * 3];

    let swept_bb = compute_framing_aabb_2d(rig, clip);
    let ss = cfg.ssaa.max(1);
    let rw = cfg.tile_width * ss;
    let rh = cfg.tile_height * ss;
    let cam = OrthoCamera2D::fit_aabb(&swept_bb, rw, rh, 0.14);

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
        let draw_order = match clip {
            Some(c) => c.draw_order_at(rig, t),
            None => rig.draw_order_links(),
        };
        let (red_links, hit_points) = collect_hits_at_time_2d(lint, t, half_bin, n_tiles == 1);

        let cloth_verts = sample_cloth_verts_2d(rig, clip, t);
        let mut canvas = Canvas2D::new_studio(rw, rh, cfg.dark_theme);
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
                draw_grid: cfg.draw_ground_grid,
                draw_bones: cfg.draw_bones,
                dark_theme: cfg.dark_theme,
                ssaa: ss,
            },
        );
        if cfg.draw_bones {
            render_gamedev_overlays_2d(&mut canvas, &cam, rig, clip, &poses, t, ss);
        }

        let tile_rgb = canvas.downsample_box_rgb(ss);
        let col = tile_idx % cfg.cols;
        let row = tile_idx / cfg.cols;
        let ox = col * cfg.tile_width;
        let oy = row * cfg.tile_height;
        for y in 0..cfg.tile_height {
            for x in 0..cfg.tile_width {
                let px = tile_rgb[y * cfg.tile_width + x];
                let border = cfg.draw_chrome
                    && (x == 0 || y == 0 || x + 1 == cfg.tile_width || y + 1 == cfg.tile_height);
                let out_px = if border {
                    if cfg.dark_theme { [46, 48, 56] } else { [196, 204, 216] }
                } else {
                    px
                };
                let dst = ((oy + y) * total_w + (ox + x)) * 3;
                sheet_rgb[dst] = out_px[0];
                sheet_rgb[dst + 1] = out_px[1];
                sheet_rgb[dst + 2] = out_px[2];
            }
        }

        if cfg.draw_chrome {
            let label = format!("F{:02} {:.2}S", tile_idx + 1, t);
            draw_hud_pill(
                &mut sheet_rgb,
                total_w,
                total_h,
                ox + 8,
                oy + 8,
                &label,
                cfg.dark_theme,
            );
        }
    }

    encode_rgb_png(total_w as u32, total_h as u32, &sheet_rgb)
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
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        _ => [0; 7],
    }
}

fn draw_hud_pill(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    x0: usize,
    y0: usize,
    text: &str,
    dark: bool,
) {
    let char_w = 6usize;
    let pad_x = 5usize;
    let pad_y = 3usize;
    let pw = text.len() * char_w + pad_x * 2;
    let ph = 7 + pad_y * 2;
    let bg = if dark { [28u8, 32, 40] } else { [234u8, 239, 247] };
    let border = if dark { [68u8, 76, 90] } else { [186u8, 196, 212] };
    let fg = if dark { [226u8, 232, 244] } else { [36u8, 44, 58] };

    for py in 0..ph {
        let y = y0 + py;
        if y >= img_h { continue; }
        for px in 0..pw {
            let x = x0 + px;
            if x >= img_w { continue; }
            let is_b = px == 0 || py == 0 || px + 1 == pw || py + 1 == ph;
            let c = if is_b { border } else { bg };
            let idx = (y * img_w + x) * 3;
            rgb[idx] = c[0];
            rgb[idx + 1] = c[1];
            rgb[idx + 2] = c[2];
        }
    }

    for (ci, ch) in text.chars().enumerate() {
        let rows = glyph_5x7(ch);
        let gx = x0 + pad_x + ci * char_w;
        for (ry, &bits) in rows.iter().enumerate() {
            let y = y0 + pad_y + ry;
            if y >= img_h { continue; }
            for rx in 0..5 {
                if (bits & (1 << (4 - rx))) != 0 {
                    let x = gx + rx;
                    if x < img_w {
                        let idx = (y * img_w + x) * 3;
                        rgb[idx] = fg[0];
                        rgb[idx + 1] = fg[1];
                        rgb[idx + 2] = fg[2];
                    }
                }
            }
        }
    }
}
