use crate::inertia::compute_polyhedral_inertia;
use bonedry_core::{Link, LinkId, MassProperties, RigGraph, SkinBinding, Transform, TriMesh};
use std::sync::Arc;

#[derive(Debug, Clone)]
pub struct PartInput {
    pub name: String,
    pub mesh: Arc<TriMesh>,
    pub rest_world: Transform,
    pub tags: Vec<String>,
}

/// Bind each named part 100% rigidly (`w = 1.0`) into an MJCF-superset `RigGraph`,
/// automatically computing exact polyhedral inertia from each part's mesh.
pub fn bind_rigid_assembly(
    rig_name: impl Into<String>,
    parts: &[PartInput],
    root_name: Option<&str>,
    density: f64,
) -> Result<RigGraph, String> {
    if parts.is_empty() {
        return Err("cannot build rig from empty part list".into());
    }
    let mut rig = RigGraph::new(rig_name);
    let mut root_id = LinkId(0);
    let mut found_root = root_name.is_none();

    for (idx, part) in parts.iter().enumerate() {
        let id = LinkId(idx);
        let is_root = match root_name {
            Some(rn) => part.name == rn,
            None => idx == 0,
        };
        if is_root {
            root_id = id;
            found_root = true;
        }
        let inertial = compute_polyhedral_inertia(&part.mesh, density);
        rig.links.push(Link {
            id,
            name: part.name.clone(),
            mesh: Some(Arc::clone(&part.mesh)),
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            rest_world: part.rest_world,
            bone_tail_local: None,
            inertial,
            is_static: is_root,
            tags: part.tags.clone(),
            skin: SkinBinding::Rigid { link_id: id },
        });
    }

    if !found_root {
        return Err(format!(
            "root part '{}' not found in assembly",
            root_name.unwrap_or_default()
        ));
    }
    rig.root = root_id;
    Ok(rig)
}

/// Recompute exact Blow & Binstock mass properties across all links in `rig` at `density` (kg/m^3).
pub fn recompute_rig_inertia(rig: &mut RigGraph, density: f64) {
    for link in &mut rig.links {
        if let Some(ref mesh) = link.mesh {
            link.inertial = compute_polyhedral_inertia(mesh, density);
        } else {
            link.inertial = MassProperties { density, ..link.inertial.clone() };
        }
    }
}
