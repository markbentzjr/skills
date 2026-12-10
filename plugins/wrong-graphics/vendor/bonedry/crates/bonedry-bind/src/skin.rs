use bonedry_core::{LinkId, SkinBinding, TriMesh};
use serde::{Deserialize, Serialize};

/// Binding method selector (Milestone 1: Rigid; Milestone 2: GeodesicVoxel, BoneHeat, Bbw).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SkinMethod {
    Rigid,
    /// Milestone 2: Dionne & de Lasa (2013) 26-connected sparse voxel Dijkstra.
    GeodesicVoxel,
    /// Milestone 2: Baran & Popovic (2007) cotangent Laplacian bone heat.
    BoneHeat,
    /// Milestone 2: Jacobson et al. (2011) Bounded Biharmonic Weights.
    Bbw,
}

/// Clean Milestone 2 extension seam for automatic skinning binders.
pub trait SkinBinder: Send + Sync {
    fn method(&self) -> SkinMethod;
    fn bind(&self, mesh: &TriMesh, owner: LinkId) -> Result<SkinBinding, String>;
}

pub struct RigidBinder;

impl SkinBinder for RigidBinder {
    fn method(&self) -> SkinMethod {
        SkinMethod::Rigid
    }

    fn bind(&self, _mesh: &TriMesh, owner: LinkId) -> Result<SkinBinding, String> {
        Ok(SkinBinding::Rigid { link_id: owner })
    }
}
