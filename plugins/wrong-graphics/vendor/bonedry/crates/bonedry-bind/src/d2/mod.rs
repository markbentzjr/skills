//! 2D binding: exact Green's theorem inertia, convex decomposition, 2D geodesic/harmonic skinning,
//! and semantic-tagged 2D procedural rig presets.

pub mod decomp;
pub mod inertia;
pub mod presets;
pub mod props2d;
pub mod rigid;
pub mod skin;

pub use decomp::{decompose_convex_2d, is_convex_ccw};
pub use inertia::{
    combine_mass_props_2d, compute_mesh2d_inertia, compute_polygon_inertia, compute_shape2d_inertia,
};
pub use presets::{
    build_biped_2d, build_car_2d, build_plant_2d, build_quadruped_2d, build_ragdoll_2d,
};
pub use props2d::{build_chest_prop_2d, build_rope_2d, build_sign_prop_2d, build_weapon_prop_2d};
pub use rigid::{bind_rigid_2d, recompute_rig2d_inertia, PartInput2D};
pub use skin::{
    bind_skin_2d, compute_cor_centers_2d, deform_cor_2d, deform_dual_complex_2d, deform_lbs_2d,
    deform_skinned_mesh_2d, Skin2DConfig, Skin2DMethod,
};
