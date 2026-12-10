//! First-class 2D XPBD Cloth Garment IR (`ClothGarment2D`, `ClothTrack2D`).

use crate::cloth::ClothMaterial;
use crate::d2::math::{Aabb2, Transform2D, Vec2};
use crate::rig::LinkId;
use serde::{Deserialize, Serialize};

/// Hard kinematic pin attaching a 2D cloth vertex to a `Link2D` in the link's local frame.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ClothPin2D {
    pub vertex: usize,
    pub link: LinkId,
    pub local_offset: Vec2,
}

/// A 2D tessellated XPBD cloth garment (cape, skirt, scarf, banner) attached to a [`crate::Rig2D`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClothGarment2D {
    pub name: String,
    /// Rest-pose world-space vertex positions (canonical Y-up meters).
    pub rest_positions: Vec<Vec2>,
    pub triangles: Vec<[u32; 3]>,
    /// Ordered closed boundary vertex indices for crisp deformed silhouette strokes.
    pub outline_indices: Vec<usize>,
    pub uvs: Vec<[f32; 2]>,
    pub color: [f32; 4],
    pub stroke: Option<([f32; 4], f64)>,
    pub z_order: i32,
    pub pins: Vec<ClothPin2D>,
    pub material: ClothMaterial,
}

impl ClothGarment2D {
    /// Generate a wide, naturally flared 2D cloth cloak/cape behind `attach_link` (canonical Y-up, facing `+X`).
    ///
    /// Unlike a skinny 2-bone stick chain, this builds a multi-column flared 2D cloth mesh
    /// (narrow at the collar, sweeping wider toward the bottom hem) with pinned shoulder vertices
    /// and a clean perimeter outline for crisp vector/raster rendering.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn make_cape_2d(
        name: impl Into<String>,
        attach_link: LinkId,
        attach_rest_world: Transform2D,
        collar_world: Vec2,
        width_top: f64,
        width_bottom: f64,
        length: f64,
        cols: usize,
        rows: usize,
        z_order: i32,
        color: [f32; 4],
        material: ClothMaterial,
    ) -> Self {
        let cols = cols.max(2);
        let rows = rows.max(3);
        let mut rest_positions = Vec::with_capacity(cols * rows);
        let mut uvs = Vec::with_capacity(cols * rows);
        let mut pins = Vec::with_capacity(cols);
        let inv_attach = attach_rest_world.inverse();

        for r in 0..rows {
            let v = (r as f64) / ((rows - 1) as f64);
            let w = width_top + (width_bottom - width_top) * v.powf(0.85);
            // Sweep gently back behind the torso (-X) and downward (-Y)
            let center_x = collar_world.x - 0.14 * v - 0.06 * v * v;
            let y = collar_world.y - length * v;
            for c in 0..cols {
                let u = (c as f64) / ((cols - 1) as f64);
                // u = 0 is outer/back trailing edge (-X), u = 1 is inner edge closer to torso (+X)
                let x = center_x + (u - 0.65) * w;
                // Slight hem scallop curvature
                let y_hem = y + 0.025 * v * (u - 0.5).abs();
                let p = Vec2::new(x, y_hem);
                let vi = rest_positions.len();
                rest_positions.push(p);
                uvs.push([u as f32, v as f32]);
                if r == 0 {
                    pins.push(ClothPin2D {
                        vertex: vi,
                        link: attach_link,
                        local_offset: inv_attach.transform_point(p),
                    });
                }
            }
        }

        let mut triangles = Vec::with_capacity((cols - 1) * (rows - 1) * 2);
        for r in 0..(rows - 1) {
            for c in 0..(cols - 1) {
                let i00 = (r * cols + c) as u32;
                let i10 = (r * cols + c + 1) as u32;
                let i01 = ((r + 1) * cols + c) as u32;
                let i11 = ((r + 1) * cols + c + 1) as u32;
                // CCW winding in Y-up: i00 (top-left), i01 (bot-left), i11 (bot-right), i10 (top-right)
                triangles.push([i00, i01, i11]);
                triangles.push([i00, i11, i10]);
            }
        }

        // Closed CCW perimeter outline: top row (right->left), left edge (top->bot), bottom hem (left->right), right edge (bot->top)
        let mut outline_indices = Vec::with_capacity(2 * cols + 2 * rows - 4);
        for c in (0..cols).rev() {
            outline_indices.push(c);
        }
        for r in 1..rows {
            outline_indices.push(r * cols);
        }
        for c in 1..cols {
            outline_indices.push((rows - 1) * cols + c);
        }
        for r in (1..(rows - 1)).rev() {
            outline_indices.push(r * cols + (cols - 1));
        }

        Self {
            name: name.into(),
            rest_positions,
            triangles,
            outline_indices,
            uvs,
            color,
            stroke: Some(([0.14, 0.14, 0.18, 1.0], 0.008)),
            z_order,
            pins,
            material,
        }
    }

    /// Generate a tapered 2D XPBD ponytail / hair ribbon attached behind `head`.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn make_hair_2d(
        name: impl Into<String>,
        attach_link: LinkId,
        attach_rest_world: Transform2D,
        root_world: Vec2,
        width: f64,
        length: f64,
        cols: usize,
        rows: usize,
        z_order: i32,
        color: [f32; 4],
        material: ClothMaterial,
    ) -> Self {
        let cols = cols.max(2);
        let rows = rows.max(3);
        let mut rest_positions = Vec::with_capacity(cols * rows);
        let mut uvs = Vec::with_capacity(cols * rows);
        let mut pins = Vec::with_capacity(cols);
        let inv_attach = attach_rest_world.inverse();

        for r in 0..rows {
            let v = (r as f64) / ((rows - 1) as f64);
            let w = width * (1.0 - 0.72 * v).max(0.016);
            let cx = root_world.x - 0.14 * v - 0.08 * v * v;
            let cy = root_world.y + 0.03 * (v * std::f64::consts::PI).sin() - length * v;
            for c in 0..cols {
                let u = (c as f64) / ((cols - 1) as f64);
                let x = cx + (u - 0.5) * w;
                let p = Vec2::new(x, cy);
                let vi = rest_positions.len();
                rest_positions.push(p);
                uvs.push([u as f32, v as f32]);
                if r == 0 {
                    pins.push(ClothPin2D {
                        vertex: vi,
                        link: attach_link,
                        local_offset: inv_attach.transform_point(p),
                    });
                }
            }
        }
        let mut triangles = Vec::with_capacity((cols - 1) * (rows - 1) * 2);
        for r in 0..(rows - 1) {
            for c in 0..(cols - 1) {
                let i00 = (r * cols + c) as u32;
                let i10 = (r * cols + c + 1) as u32;
                let i01 = ((r + 1) * cols + c) as u32;
                let i11 = ((r + 1) * cols + c + 1) as u32;
                triangles.push([i00, i01, i11]);
                triangles.push([i00, i11, i10]);
            }
        }
        let mut outline_indices = Vec::with_capacity(2 * cols + 2 * rows - 4);
        for c in (0..cols).rev() {
            outline_indices.push(c);
        }
        for r in 1..rows {
            outline_indices.push(r * cols);
        }
        for c in 1..cols {
            outline_indices.push((rows - 1) * cols + c);
        }
        for r in (1..(rows - 1)).rev() {
            outline_indices.push(r * cols + (cols - 1));
        }
        Self {
            name: name.into(),
            rest_positions,
            triangles,
            outline_indices,
            uvs,
            color,
            stroke: Some(([0.14, 0.12, 0.10, 1.0], 0.010)),
            z_order,
            pins,
            material,
        }
    }

    /// Generate a 2D side-view flared skirt pinned at the waist (`attach_link`).
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn make_skirt_2d(
        name: impl Into<String>,
        attach_link: LinkId,
        attach_rest_world: Transform2D,
        waist_world: Vec2,
        width_top: f64,
        width_bottom: f64,
        length: f64,
        cols: usize,
        rows: usize,
        z_order: i32,
        color: [f32; 4],
        material: ClothMaterial,
    ) -> Self {
        let cols = cols.max(3);
        let rows = rows.max(3);
        let mut rest_positions = Vec::with_capacity(cols * rows);
        let mut uvs = Vec::with_capacity(cols * rows);
        let mut pins = Vec::with_capacity(cols);
        let inv_attach = attach_rest_world.inverse();

        for r in 0..rows {
            let v = (r as f64) / ((rows - 1) as f64);
            let w = width_top + (width_bottom - width_top) * v;
            let y = waist_world.y - length * v;
            for c in 0..cols {
                let u = (c as f64) / ((cols - 1) as f64);
                let x = waist_world.x + (u - 0.5) * w;
                let p = Vec2::new(x, y);
                let vi = rest_positions.len();
                rest_positions.push(p);
                uvs.push([u as f32, v as f32]);
                if r == 0 {
                    pins.push(ClothPin2D {
                        vertex: vi,
                        link: attach_link,
                        local_offset: inv_attach.transform_point(p),
                    });
                }
            }
        }

        let mut triangles = Vec::with_capacity((cols - 1) * (rows - 1) * 2);
        for r in 0..(rows - 1) {
            for c in 0..(cols - 1) {
                let i00 = (r * cols + c) as u32;
                let i10 = (r * cols + c + 1) as u32;
                let i01 = ((r + 1) * cols + c) as u32;
                let i11 = ((r + 1) * cols + c + 1) as u32;
                triangles.push([i00, i01, i11]);
                triangles.push([i00, i11, i10]);
            }
        }

        let mut outline_indices = Vec::with_capacity(2 * cols + 2 * rows - 4);
        for c in (0..cols).rev() {
            outline_indices.push(c);
        }
        for r in 1..rows {
            outline_indices.push(r * cols);
        }
        for c in 1..cols {
            outline_indices.push((rows - 1) * cols + c);
        }
        for r in (1..(rows - 1)).rev() {
            outline_indices.push(r * cols + (cols - 1));
        }

        Self {
            name: name.into(),
            rest_positions,
            triangles,
            outline_indices,
            uvs,
            color,
            stroke: Some(([0.14, 0.14, 0.18, 1.0], 0.008)),
            z_order,
            pins,
            material,
        }
    }

    #[must_use]
    pub fn aabb(&self) -> Aabb2 {
        let mut bb = Aabb2::EMPTY;
        for &p in &self.rest_positions {
            bb = bb.union(&Aabb2::from_point(p));
        }
        bb
    }
}

/// Sampled per-frame world-space vertex positions for a 2D [`ClothGarment2D`] in a [`crate::Clip2D`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClothTrack2D {
    pub garment_name: String,
    pub frames: Vec<Vec<Vec2>>,
}
