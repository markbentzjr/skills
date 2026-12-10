//! Core 2D Exporters: `.png` (8-frame 2D contact sheet), `.spritesheet.png` (+ `.atlas.json`),
//! `.svg` (vector contact sheet), `.anim.svg` (animated SVG), `.bd2d.json`, and `.glb` (2D->3D bridge).

pub mod bd2d_json;
pub mod bridge_3d;

pub use bd2d_json::export_bd2d_json_bytes;
pub use bridge_3d::{
    extrude_clip_2d_to_3d, extrude_mesh2d_to_3d, extrude_rig_2d_to_3d, project_rig_3d_to_2d,
};

use crate::glb_export::export_glb_bytes;
use bonedry_core::{ExportArtifact, ExportContext, ExportContext2D, ExporterAddon};
use bonedry_render::{
    render_animated_svg_2d, render_contact_sheet_2d_png, render_spritesheet_2d,
    render_svg_contact_sheet_2d, render_telemetry_sheet_2d_png, ContactSheetConfig,
    SpritesheetConfig2D,
};
use std::path::{Path, PathBuf};

fn companion_atlas_path(base: &Path) -> PathBuf {
    let mut p = base.to_path_buf();
    let fname = base.file_name().and_then(|s| s.to_str()).unwrap_or("sheet");
    let stem = fname
        .strip_suffix(".spritesheet.png")
        .or_else(|| fname.strip_suffix(".png"))
        .unwrap_or(fname);
    p.set_file_name(format!("{stem}.atlas.json"));
    p
}

pub struct Core2DContactSheetExporter;
impl ExporterAddon for Core2DContactSheetExporter {
    fn id(&self) -> &str { "core2d.png" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("core2d.png is 2D-only".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".png"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let bytes = render_contact_sheet_2d_png(
            ctx.rig,
            ctx.clip,
            ctx.lint,
            &ContactSheetConfig::default(),
        );
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "image/png".into(),
        }])
    }
}

pub struct Core2DSpritesheetExporter;
impl ExporterAddon for Core2DSpritesheetExporter {
    fn id(&self) -> &str { "core2d.spritesheet" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("core2d.spritesheet is 2D-only".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".spritesheet.png"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let (png_bytes, atlas_json) =
            render_spritesheet_2d(ctx.rig, ctx.clip, &SpritesheetConfig2D::default());
        Ok(vec![
            ExportArtifact {
                path: ctx.requested_path.clone(),
                bytes: png_bytes,
                mime: "image/png".into(),
            },
            ExportArtifact {
                path: companion_atlas_path(&ctx.requested_path),
                bytes: atlas_json.into_bytes(),
                mime: "application/json".into(),
            },
        ])
    }
}

pub struct Core2DSvgExporter;
impl ExporterAddon for Core2DSvgExporter {
    fn id(&self) -> &str { "core2d.svg" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("core2d.svg is 2D-only".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".svg", ".anim.svg"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let lower = ctx.requested_path.to_string_lossy().to_ascii_lowercase();
        let svg = if lower.ends_with(".anim.svg") {
            render_animated_svg_2d(ctx.rig, ctx.clip)
        } else {
            render_svg_contact_sheet_2d(ctx.rig, ctx.clip, ctx.lint)
        };
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: svg.into_bytes(),
            mime: "image/svg+xml".into(),
        }])
    }
}

pub struct Core2DJsonExporter;
impl ExporterAddon for Core2DJsonExporter {
    fn id(&self) -> &str { "core2d.json" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("core2d.json is 2D-only".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".bd2d.json"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let bytes = export_bd2d_json_bytes(ctx.rig, ctx.clip)?;
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "application/json".into(),
        }])
    }
}

pub struct Core2DTelemetrySheetExporter;
impl ExporterAddon for Core2DTelemetrySheetExporter {
    fn id(&self) -> &str { "core2d.telemetry_png" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("core2d.telemetry_png is 2D-only".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".telemetry.png"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let bytes = render_telemetry_sheet_2d_png(ctx.rig, ctx.clip, ctx.lint);
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "image/png".into(),
        }])
    }
}

pub struct Core2DGlbBridgeExporter;
impl ExporterAddon for Core2DGlbBridgeExporter {
    fn id(&self) -> &str { "core2d.glb" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("core2d.glb is 2D-only".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".glb"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let depth = 0.03;
        let rig3 = extrude_rig_2d_to_3d(ctx.rig, depth);
        let clip3 = ctx.clip.map(|c| extrude_clip_2d_to_3d(ctx.rig, c, depth));
        let bytes = export_glb_bytes(&rig3, clip3.as_ref())?;
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "model/gltf-binary".into(),
        }])
    }
}
