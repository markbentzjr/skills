//! 2D Kinematics, Physics & IK Solvers: `SE(2)` FK, SAT/Manifold Collisions, Müller (2020)
//! Rigid-Body XPBD, Analytic Soft/Stretchy 2-Bone IK, Planar FABRIK, SDLS Jacobian IK, and Path IK.

pub mod cloth2d;
pub mod collision;
pub mod fabrik;
pub mod fk;
pub mod ik_2bone;
pub mod ik_sdls;
pub mod path_ik;
pub mod xpbd;

pub use cloth2d::{simulate_cloth_2d, ClothSim2DConfig};

pub use collision::{
    link_pair_distance_2d, resolve_clip_collisions_2d, shape_pair_distance_2d, ColliderSet2D,
    CollisionResolveConfig2D, ContactManifold2D, ContactPoint2D, DistanceResult2D, LinkCollider2D,
};
pub use fabrik::{
    solve_fabrik_2d, solve_fabrik_multi_branch_2d, Fabrik2DConfig, Fabrik2DResult,
};
pub use fk::{active_chain_dofs_2d, evaluate_fk_2d, extract_joint_values_2d, ChainDof2D};
pub use ik_2bone::{solve_two_bone_ik_2d, TwoBone2DConfig, TwoBone2DResult};
pub use ik_sdls::{solve_sdls_ik_2d, EffectorTarget2D, Sdls2DConfig, Sdls2DResult};
pub use path_ik::{apply_path_constraint_2d, apply_transform_constraints_2d};
pub use xpbd::{JointDrive2D, XpbdConfig2D, XpbdSolver2D, XpbdStepReport2D};
