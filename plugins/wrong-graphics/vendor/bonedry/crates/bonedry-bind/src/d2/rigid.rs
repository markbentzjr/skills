use crate::d2::decomp::decompose_convex_2d;
use crate::d2::inertia::{combine_mass_props_2d, compute_mesh2d_inertia, compute_shape2d_inertia};
use bonedry_core::{Link2D, LinkId, Mesh2D, Rig2D, Shape2D, Transform2D, Vec2};
use std::sync::Arc;

/// Input descriptor for binding a 2D part into a [`Rig2D`].
#[derive(Debug, Clone)]
pub struct PartInput2D {
    pub name: String,
    pub mesh: Option<Arc<Mesh2D>>,
    pub colliders: Vec<Shape2D>,
    pub rest_world: Transform2D,
    pub z_order: i32,
    pub is_static: bool,
    pub restitution: f64,
    pub friction: f64,
    pub density: Option<f64>,
    pub tags: Vec<String>,
}

/// Bind a set of named 2D parts into a [`Rig2D`] with exact Green's theorem inertia
/// and automatic Hertel–Mehlhorn convex collision hulls when explicit colliders are absent.
pub fn bind_rigid_2d(
    rig_name: impl Into<String>,
    root_name: Option<&str>,
    parts: &[PartInput2D],
    default_density: f64,
    gravity: Vec2,
    ground_y: Option<f64>,
    ppu: f64,
) -> Result<Rig2D, String> {
    if parts.is_empty() {
        return Err("bind_rigid_2d requires at least one 2D part".into());
    }
    let mut rig = Rig2D::new(rig_name);
    rig.gravity = gravity;
    rig.ground_y = ground_y;
    rig.ppu = ppu.max(1.0);

    let root_idx = if let Some(rn) = root_name {
        parts
            .iter()
            .position(|p| p.name == rn)
            .ok_or_else(|| format!("root 2D part '{rn}' not found in assembly"))?
    } else {
        0
    };
    rig.root = LinkId(root_idx);

    for (i, part) in parts.iter().enumerate() {
        let density = part.density.unwrap_or(default_density).max(1e-6);
        let colliders = if !part.colliders.is_empty() {
            part.colliders.clone()
        } else if let Some(ref mesh) = part.mesh {
            decompose_convex_2d(&mesh.outline)
        } else {
            Vec::new()
        };

        let inertial = if !part.colliders.is_empty() {
            let props: Vec<_> = part
                .colliders
                .iter()
                .map(|c| compute_shape2d_inertia(c, density))
                .collect();
            combine_mass_props_2d(&props)
        } else if let Some(ref mesh) = part.mesh {
            compute_mesh2d_inertia(mesh, density)
        } else {
            combine_mass_props_2d(&[])
        };

        let is_static = part.is_static || (root_name.is_some() && i == root_idx);

        rig.links.push(Link2D {
            id: LinkId(i),
            name: part.name.clone(),
            mesh: part.mesh.clone(),
            colliders,
            rest_world: part.rest_world,
            bone_length: None,
            z_order: part.z_order,
            inertial,
            is_static,
            restitution: part.restitution,
            friction: part.friction,
            inherit_rotation: true,
            inherit_scale: true,
            tags: part.tags.clone(),
        });
    }

    Ok(rig)
}

/// Recompute exact 2D inertial properties for all links in a [`Rig2D`] using `density` (kg/m²).
pub fn recompute_rig2d_inertia(rig: &mut Rig2D, density: f64) {
    let density = density.max(1e-6);
    for link in &mut rig.links {
        if !link.colliders.is_empty() {
            let props: Vec<_> = link
                .colliders
                .iter()
                .map(|c| compute_shape2d_inertia(c, density))
                .collect();
            link.inertial = combine_mass_props_2d(&props);
        } else if let Some(ref mesh) = link.mesh {
            link.inertial = compute_mesh2d_inertia(mesh, density);
        }
    }
}
