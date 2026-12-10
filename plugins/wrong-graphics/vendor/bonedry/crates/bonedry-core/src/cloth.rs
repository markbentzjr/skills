//! First-class 3D XPBD Cloth Garment IR (`ClothGarment3D`, `ClothTrack3D`, `ClothMaterial`).

use crate::math::{Aabb, Transform, Vec3};
use crate::rig::LinkId;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Physical fabric material parameters shared across 3D and 2D XPBD cloth solvers.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ClothMaterial {
    /// Area density in `kg / m^2` (cotton ~0.22, silk ~0.08, wool cape ~0.35, leather ~0.85).
    pub density_kg_m2: f64,
    /// XPBD stretch compliance `α_s` (`m / N`; `0.0` = inextensible, `1e-5` = crisp woven, `5e-3` = stretchy knit).
    pub stretch_compliance: f64,
    /// XPBD bending compliance `α_b` (`1e-2` = crisp cloak/canvas, `0.3` = soft cotton, `2.0` = silk).
    pub bend_compliance: f64,
    /// Aerodynamic drag coefficient (`0.1`..`2.0`).
    pub drag: f64,
    /// Aerodynamic lift coefficient (`0.0`..`1.0`).
    pub lift: f64,
    /// Velocity damping (`1/s`).
    pub damping: f64,
    /// Cloth collision thickness offset in meters.
    pub thickness: f64,
    /// Coulomb friction against body colliders and ground.
    pub friction: f64,
}

impl Default for ClothMaterial {
    fn default() -> Self {
        Self::cape()
    }
}

impl ClothMaterial {
    #[must_use]
    pub fn cape() -> Self {
        Self {
            density_kg_m2: 0.28,
            stretch_compliance: 2e-5,
            bend_compliance: 0.12,
            drag: 0.55,
            lift: 0.25,
            damping: 0.45,
            thickness: 0.014,
            friction: 0.35,
        }
    }

    #[must_use]
    pub fn silk() -> Self {
        Self {
            density_kg_m2: 0.09,
            stretch_compliance: 5e-5,
            bend_compliance: 1.2,
            drag: 0.85,
            lift: 0.45,
            damping: 0.35,
            thickness: 0.008,
            friction: 0.20,
        }
    }

    #[must_use]
    pub fn cotton() -> Self {
        Self {
            density_kg_m2: 0.22,
            stretch_compliance: 2e-5,
            bend_compliance: 0.25,
            drag: 0.45,
            lift: 0.18,
            damping: 0.55,
            thickness: 0.012,
            friction: 0.45,
        }
    }

    #[must_use]
    pub fn leather() -> Self {
        Self {
            density_kg_m2: 0.75,
            stretch_compliance: 5e-6,
            bend_compliance: 0.015,
            drag: 0.25,
            lift: 0.08,
            damping: 0.80,
            thickness: 0.018,
            friction: 0.60,
        }
    }

    #[must_use]
    pub fn hair() -> Self {
        Self {
            density_kg_m2: 0.14,
            stretch_compliance: 1e-5,
            bend_compliance: 0.45,
            drag: 0.72,
            lift: 0.32,
            damping: 0.42,
            thickness: 0.010,
            friction: 0.25,
        }
    }

    #[must_use]
    pub fn from_preset(name: &str) -> Self {
        match name.to_ascii_lowercase().as_str() {
            "silk" | "scarf" | "chiffon" => Self::silk(),
            "cotton" | "linen" | "skirt" => Self::cotton(),
            "leather" | "heavy" | "armor" => Self::leather(),
            "hair" | "ponytail" | "mane" => Self::hair(),
            _ => Self::cape(),
        }
    }
}

/// Hard kinematic pin attaching a cloth vertex to a rig link in the link's local frame.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ClothPin3D {
    pub vertex: usize,
    pub link: LinkId,
    pub local_offset: Vec3,
}

/// A 3D triangulated XPBD cloth garment attached to a [`crate::RigGraph`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClothGarment3D {
    pub name: String,
    /// Rest-pose world-space vertex positions (canonical Z-up meters).
    pub rest_positions: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub color: [f32; 4],
    pub pins: Vec<ClothPin3D>,
    pub material: ClothMaterial,
}

impl ClothGarment3D {
    /// Generate a tapered 3D XPBD ponytail / hair ribbon attached to `head`.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn make_hair_3d(
        name: impl Into<String>,
        attach_link: LinkId,
        attach_rest_world: Transform,
        root_world: Vec3,
        width: f64,
        length: f64,
        cols: usize,
        rows: usize,
        color: [f32; 4],
        material: ClothMaterial,
    ) -> Self {
        let cols = cols.max(2);
        let rows = rows.max(3);
        let mut rest_positions = Vec::with_capacity(cols * rows);
        let mut uvs = Vec::with_capacity(cols * rows);
        let mut pins = Vec::with_capacity(cols);
        let inv_attach = attach_rest_world.inverse_rigid();

        for r in 0..rows {
            let v = (r as f64) / ((rows - 1) as f64);
            // Taper sharply toward ponytail tip
            let w = width * (1.0 - 0.72 * v).max(0.015);
            let back_x = -0.04 - 0.20 * v - 0.05 * v * v;
            let z = root_world.z + 0.04 * (v * std::f64::consts::PI).sin() - length * v;
            for c in 0..cols {
                let u = (c as f64) / ((cols - 1) as f64);
                let y = root_world.y + (u - 0.5) * w;
                let p = Vec3::new(root_world.x + back_x, y, z);
                let vi = rest_positions.len();
                rest_positions.push(p);
                uvs.push([u as f32, v as f32]);
                if r == 0 {
                    pins.push(ClothPin3D {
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
        Self {
            name: name.into(),
            rest_positions,
            triangles,
            uvs,
            color,
            pins,
            material,
        }
    }

    /// Generate a flared 3D cape draped behind `attach_link` (canonical Z-up, character facing `+X`).
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn make_cape_3d(
        name: impl Into<String>,
        attach_link: LinkId,
        attach_rest_world: Transform,
        collar_center_world: Vec3,
        width_top: f64,
        width_bottom: f64,
        length: f64,
        cols: usize,
        rows: usize,
        color: [f32; 4],
        material: ClothMaterial,
    ) -> Self {
        let cols = cols.max(2);
        let rows = rows.max(2);
        let mut rest_positions = Vec::with_capacity(cols * rows);
        let mut uvs = Vec::with_capacity(cols * rows);
        let mut pins = Vec::with_capacity(cols);
        let inv_attach = attach_rest_world.inverse_rigid();

        for r in 0..rows {
            let v = (r as f64) / ((rows - 1) as f64);
            let w = width_top + (width_bottom - width_top) * v;
            // Subtle backward drape curve so cape clears the back immediately at rest
            let back_x = -0.02 - 0.14 * v - 0.04 * v * v;
            let z = collar_center_world.z - length * v;
            for c in 0..cols {
                let u = (c as f64) / ((cols - 1) as f64);
                let y = collar_center_world.y + (u - 0.5) * w;
                // Gentle collar arch around the shoulders
                let arch_x = 0.03 * (1.0 - (2.0 * u - 1.0).powi(2)) * (1.0 - v);
                let p = Vec3::new(collar_center_world.x + back_x - arch_x, y, z);
                let vi = rest_positions.len();
                rest_positions.push(p);
                uvs.push([u as f32, v as f32]);
                if r == 0 {
                    pins.push(ClothPin3D {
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

        Self {
            name: name.into(),
            rest_positions,
            triangles,
            uvs,
            color,
            pins,
            material,
        }
    }

    /// Generate a 3D wrap-around flared skirt pinned around `attach_link` (canonical Z-up).
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn make_skirt_3d(
        name: impl Into<String>,
        attach_link: LinkId,
        attach_rest_world: Transform,
        waist_center_world: Vec3,
        waist_radius: f64,
        hem_radius: f64,
        length: f64,
        segs: usize,
        rows: usize,
        color: [f32; 4],
        material: ClothMaterial,
    ) -> Self {
        let segs = segs.max(8);
        let rows = rows.max(2);
        let mut rest_positions = Vec::with_capacity(segs * rows);
        let mut uvs = Vec::with_capacity(segs * rows);
        let mut pins = Vec::with_capacity(segs);
        let inv_attach = attach_rest_world.inverse_rigid();

        for r in 0..rows {
            let v = (r as f64) / ((rows - 1) as f64);
            let rad = waist_radius + (hem_radius - waist_radius) * v;
            let z = waist_center_world.z - length * v;
            for s in 0..segs {
                let u = (s as f64) / (segs as f64);
                let ang = 2.0 * PI * u;
                let p = Vec3::new(
                    waist_center_world.x + rad * ang.cos(),
                    waist_center_world.y + rad * ang.sin(),
                    z,
                );
                let vi = rest_positions.len();
                rest_positions.push(p);
                uvs.push([u as f32, v as f32]);
                if r == 0 {
                    pins.push(ClothPin3D {
                        vertex: vi,
                        link: attach_link,
                        local_offset: inv_attach.transform_point(p),
                    });
                }
            }
        }

        let mut triangles = Vec::with_capacity(segs * (rows - 1) * 2);
        for r in 0..(rows - 1) {
            for s in 0..segs {
                let sn = (s + 1) % segs;
                let i00 = (r * segs + s) as u32;
                let i10 = (r * segs + sn) as u32;
                let i01 = ((r + 1) * segs + s) as u32;
                let i11 = ((r + 1) * segs + sn) as u32;
                triangles.push([i00, i10, i11]);
                triangles.push([i00, i11, i01]);
            }
        }

        Self {
            name: name.into(),
            rest_positions,
            triangles,
            uvs,
            color,
            pins,
            material,
        }
    }

    /// Generate a hanging 3D cloth panel / banner pinned along its top edge.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn make_panel_3d(
        name: impl Into<String>,
        attach_link: LinkId,
        attach_rest_world: Transform,
        top_center_world: Vec3,
        width: f64,
        height: f64,
        cols: usize,
        rows: usize,
        color: [f32; 4],
        material: ClothMaterial,
    ) -> Self {
        Self::make_cape_3d(
            name,
            attach_link,
            attach_rest_world,
            top_center_world,
            width,
            width,
            height,
            cols,
            rows,
            color,
            material,
        )
    }

    #[must_use]
    pub fn aabb(&self) -> Aabb {
        let mut bb = Aabb::EMPTY;
        for &p in &self.rest_positions {
            bb = bb.union(&Aabb::from_point(p));
        }
        bb
    }
}

/// Sampled per-frame world-space vertex positions for a 3D [`ClothGarment3D`] in a [`crate::Clip`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClothTrack3D {
    pub garment_name: String,
    pub frames: Vec<Vec<Vec3>>,
}

/// Guide-driven 3D hair/fur groom descriptor (`UsdGeomBasisCurves` export + zero-GPU preview).
///
/// Sparse XPBD guide strands (`num_guides`) are simulated physically and interpolated at bake/render
/// time into dense clumped render strands (`num_strands`) with tapered root-to-tip widths.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GroomCurves3D {
    pub name: String,
    pub attach_link: LinkId,
    /// Guide roots in the attaching link's local frame.
    pub guide_roots_local: Vec<Vec3>,
    /// Rest-pose world-space CVs for each guide strand (`[guide_idx][cv_idx]`).
    pub guide_rest_cvs: Vec<Vec<Vec3>>,
    /// Number of CVs per strand (>= 4 for cubic Catmull-Rom `UsdGeomBasisCurves`).
    pub cvs_per_strand: usize,
    /// Total interpolated render strands generated from the simulated guides.
    pub num_strands: usize,
    /// Strand clump strength toward nearest guide (`0.0` = uniform spread, `1.0` = tight tip clump).
    pub clump: f64,
    /// Strand width at root in meters.
    pub width_root: f64,
    /// Strand width at tip in meters.
    pub width_tip: f64,
    pub color: [f32; 4],
    pub material: ClothMaterial,
}

impl GroomCurves3D {
    /// Generate a guide-driven 3D scalp/ponytail groom attached to `attach_link`.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn make_groom_3d(
        name: impl Into<String>,
        attach_link: LinkId,
        attach_rest_world: Transform,
        scalp_center_world: Vec3,
        scalp_radius: f64,
        length: f64,
        num_guides: usize,
        num_strands: usize,
        cvs_per_strand: usize,
        clump: f64,
        width_root: f64,
        width_tip: f64,
        color: [f32; 4],
        material: ClothMaterial,
    ) -> Self {
        let num_guides = num_guides.clamp(3, 32);
        let num_strands = num_strands.clamp(num_guides, 512);
        let cvs = cvs_per_strand.clamp(4, 16);
        let inv_attach = attach_rest_world.inverse_rigid();

        let mut guide_roots_local = Vec::with_capacity(num_guides);
        let mut guide_rest_cvs = Vec::with_capacity(num_guides);

        for g in 0..num_guides {
            let frac = if num_guides > 1 {
                (g as f64) / ((num_guides - 1) as f64)
            } else {
                0.5
            };
            // Fan guide roots across the back/crown arc of the head (-X back, +/-Y sides)
            let az = -PI + (frac - 0.5) * 1.45;
            let ring_r = scalp_radius * (0.65 + 0.35 * ((g % 2) as f64));
            let root_w = Vec3::new(
                scalp_center_world.x + ring_r * az.cos(),
                scalp_center_world.y + ring_r * az.sin(),
                scalp_center_world.z + scalp_radius * (0.45 - 0.25 * ((g % 2) as f64)),
            );
            guide_roots_local.push(inv_attach.transform_point(root_w));

            let mut strand = Vec::with_capacity(cvs);
            let out_dir = Vec3::new(az.cos(), az.sin(), 0.0).normalize_or_zero();
            for k in 0..cvs {
                let u = (k as f64) / ((cvs - 1) as f64);
                // Natural arch off the skull followed by gravity drape
                let outward = (0.04 + 0.14 * u + 0.05 * u * u) * length.max(0.15);
                let drop = length * (u * u * 0.55 + u * 0.45);
                let arch_z = 0.03 * (u * PI).sin();
                strand.push(root_w + out_dir * outward + Vec3::new(0.0, 0.0, arch_z - drop));
            }
            guide_rest_cvs.push(strand);
        }

        Self {
            name: name.into(),
            attach_link,
            guide_roots_local,
            guide_rest_cvs,
            cvs_per_strand: cvs,
            num_strands,
            clump: clump.clamp(0.0, 1.0),
            width_root: width_root.max(0.0005),
            width_tip: width_tip.max(0.0002),
            color,
            material,
        }
    }

    #[must_use]
    pub fn aabb(&self) -> Aabb {
        let mut bb = Aabb::EMPTY;
        for strand in &self.guide_rest_cvs {
            for &p in strand {
                bb = bb.union(&Aabb::from_point(p));
            }
        }
        bb
    }
}

/// Sampled per-frame world-space control vertices for a [`GroomCurves3D`] in a [`crate::Clip`].
/// Each frame stores `num_strands * cvs_per_strand` flattened points (`strand * cvs_per_strand + cv`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GroomTrack3D {
    pub groom_name: String,
    pub num_strands: usize,
    pub cvs_per_strand: usize,
    pub frames: Vec<Vec<Vec3>>,
}
