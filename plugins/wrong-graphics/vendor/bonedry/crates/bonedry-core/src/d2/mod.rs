//! First-class 2D math, vector shapes, triangulation, SVG import, Rig2D, and Clip2D IR.

pub mod clip;
pub mod cloth;
pub mod math;
pub mod rig;
pub mod shape;
pub mod svg_import;
pub mod triangulate;

pub use clip::{Clip2D, DrawOrderEvent2D, JointTrack2D, LinkTrack2D};
pub use cloth::{ClothGarment2D, ClothPin2D, ClothTrack2D};
pub use math::{angle_diff, wrap_angle_pi, Aabb2, Mat2, Rot2, Transform2D, Vec2};
pub use rig::{
    DeformMode2D, EqualityConstraint2D, IkConstraint2D, IkSolver2DKind, Joint2D, JointKind2D,
    Link2D, MassProps2D, PathConstraint2D, PathSpacing2D, Rig2D, SkinnedMesh2D,
    TransformConstraint2D,
};
pub use shape::{Mesh2D, Shape2D, Style2D};
pub use svg_import::{parse_svg_str, SvgImportOptions, SvgPart};
pub use triangulate::{
    clean_polygon_ccw, point_in_polygon, point_segment_distance, polygon_signed_area,
    triangulate_ear_clip, triangulate_polygon_refined,
};
