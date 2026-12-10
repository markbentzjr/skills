//! 2D Zero-GPU Rendering: Orthographic SSAA Rasterizer, 8-Frame Contact Sheet PNG,
//! Transparent RGBA Spritesheet + Atlas JSON, and Crisp/Animated Vector SVG.

pub mod contact_sheet2d;
pub mod raster2d;
pub mod spritesheet;
pub mod svg;
pub mod telemetry2d;

pub use contact_sheet2d::render_contact_sheet_2d_png;
pub use raster2d::{Canvas2D, Frame2DRenderOpts, OrthoCamera2D};
pub use spritesheet::{render_spritesheet_2d, SpritesheetConfig2D};
pub use svg::{render_animated_svg_2d, render_svg_contact_sheet_2d};
pub use telemetry2d::render_telemetry_sheet_2d_png;
