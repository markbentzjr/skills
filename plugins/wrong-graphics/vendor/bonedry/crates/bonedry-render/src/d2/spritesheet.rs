//! Transparent RGBA 2D Spritesheet PNG + `.atlas.json` metadata exporter.

use crate::d2::raster2d::{
    compute_framing_aabb_2d, render_rig_frame_2d, sample_cloth_verts_2d, Canvas2D,
    Frame2DRenderOpts, OrthoCamera2D,
};
use crate::png::encode_rgba_png;
use bonedry_core::{Clip2D, Rig2D};
use serde_json::json;
use std::collections::HashSet;

/// Configuration for [`render_spritesheet_2d`].
#[derive(Debug, Clone)]
pub struct SpritesheetConfig2D {
    pub frame_w: usize,
    pub frame_h: usize,
    pub cols: usize,
    pub num_frames: usize,
    pub ssaa: usize,
    pub draw_bones: bool,
}

impl Default for SpritesheetConfig2D {
    fn default() -> Self {
        Self {
            frame_w: 160,
            frame_h: 160,
            cols: 8,
            num_frames: 16,
            ssaa: 2,
            draw_bones: false,
        }
    }
}

/// Render a transparent RGBA spritesheet PNG + game-engine-ready JSON atlas descriptor.
#[must_use]
pub fn render_spritesheet_2d(
    rig: &Rig2D,
    clip: Option<&Clip2D>,
    cfg: &SpritesheetConfig2D,
) -> (Vec<u8>, String) {
    let n_frames = if clip.is_some() { cfg.num_frames.max(1) } else { 1 };
    let cols = cfg.cols.clamp(1, n_frames);
    let rows = n_frames.div_ceil(cols);
    let total_w = cols * cfg.frame_w;
    let total_h = rows * cfg.frame_h;
    let mut sheet = vec![0u8; total_w * total_h * 4];

    let swept_bb = compute_framing_aabb_2d(rig, clip);
    let ss = cfg.ssaa.max(1);
    let rw = cfg.frame_w * ss;
    let rh = cfg.frame_h * ss;
    let cam = OrthoCamera2D::fit_aabb(&swept_bb, rw, rh, 0.12);
    let empty_red = HashSet::new();

    let mut frame_entries = Vec::with_capacity(n_frames);
    for fi in 0..n_frames {
        let t = if let Some(c) = clip {
            if n_frames > 1 {
                if c.looped {
                    // For seamless looping spritesheets, exclude duplicate end frame
                    c.duration * (fi as f64) / (n_frames as f64)
                } else {
                    c.duration * (fi as f64) / ((n_frames - 1) as f64)
                }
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

        let cloth_verts = sample_cloth_verts_2d(rig, clip, t);
        let mut canvas = Canvas2D::new_transparent(rw, rh);
        render_rig_frame_2d(
            &mut canvas,
            &cam,
            rig,
            &poses,
            &cloth_verts,
            &draw_order,
            &empty_red,
            &[],
            Frame2DRenderOpts {
                draw_grid: false,
                draw_bones: cfg.draw_bones,
                dark_theme: false,
                ssaa: ss,
            },
        );
        let tile = canvas.downsample_box_rgba(ss);
        let col = fi % cols;
        let row = fi / cols;
        let ox = col * cfg.frame_w;
        let oy = row * cfg.frame_h;
        for y in 0..cfg.frame_h {
            let src_off = y * cfg.frame_w * 4;
            let dst_off = ((oy + y) * total_w + ox) * 4;
            sheet[dst_off..dst_off + cfg.frame_w * 4]
                .copy_from_slice(&tile[src_off..src_off + cfg.frame_w * 4]);
        }
        frame_entries.push(json!({
            "index": fi,
            "time_s": t,
            "x": ox,
            "y": oy,
            "w": cfg.frame_w,
            "h": cfg.frame_h,
        }));
    }

    let png_bytes = encode_rgba_png(total_w as u32, total_h as u32, &sheet);
    let atlas = json!({
        "format": "bonedry-spritesheet-v1",
        "rig": rig.name,
        "clip": clip.map(|c| c.name.as_str()).unwrap_or("rest"),
        "width": total_w,
        "height": total_h,
        "frame_w": cfg.frame_w,
        "frame_h": cfg.frame_h,
        "cols": cols,
        "rows": rows,
        "duration_s": clip.map(|c| c.duration).unwrap_or(0.0),
        "fps": clip.map(|c| c.fps).unwrap_or(30.0),
        "loop": clip.map(|c| c.looped).unwrap_or(false),
        "ppu": rig.ppu,
        "frames": frame_entries,
    });
    let atlas_json = serde_json::to_string_pretty(&atlas).unwrap_or_else(|_| "{}".into());
    (png_bytes, atlas_json)
}
