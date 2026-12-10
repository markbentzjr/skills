use crate::clip::Clip;
use crate::d2::{Clip2D, Rig2D};
use crate::math::Vec3;
use crate::rig::{LinkId, RigGraph};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LintSeverity {
    Warning,
    Error,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SweptCollision {
    pub link_a: LinkId,
    pub link_b: LinkId,
    pub link_a_name: String,
    pub link_b_name: String,
    pub toi: f64,
    pub interval_index: usize,
    pub contact_point: Vec3,
    pub normal: Vec3,
    pub min_distance: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LintIssue {
    pub severity: LintSeverity,
    pub code: String,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub time_range: Option<(f64, f64)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub links: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub contact_point: Option<Vec3>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LintReport {
    pub issues: Vec<LintIssue>,
    pub collisions: Vec<SweptCollision>,
    pub max_ldlj: Option<f64>,
}

impl LintReport {
    pub fn is_clean(&self) -> bool {
        self.issues.is_empty()
    }

    pub fn has_errors(&self) -> bool {
        self.issues.iter().any(|i| i.severity == LintSeverity::Error)
    }

    pub fn push(&mut self, issue: LintIssue) {
        self.issues.push(issue);
    }

    pub fn merge(&mut self, other: LintReport) {
        self.issues.extend(other.issues);
        self.collisions.extend(other.collisions);
        if let Some(ldlj) = other.max_ldlj {
            self.max_ldlj = Some(self.max_ldlj.map_or(ldlj, |cur| cur.min(ldlj)));
        }
    }

    /// 0-token-when-clean formatter.
    pub fn format_compact(&self) -> String {
        if self.is_clean() {
            return String::new();
        }
        let mut lines = Vec::with_capacity(self.issues.len());
        for issue in &self.issues {
            let sev = match issue.severity {
                LintSeverity::Error => "ERR",
                LintSeverity::Warning => "WARN",
            };
            lines.push(format!("[{sev} {}] {}", issue.code, issue.message));
        }
        lines.join("\n")
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AddonManifest {
    pub id: String,
    pub version: String,
    pub description: String,
    pub extensions: Vec<String>,
    pub profiles: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct ExportArtifact {
    pub path: PathBuf,
    pub bytes: Vec<u8>,
    pub mime: String,
}

pub struct ExportContext<'a> {
    pub rig: &'a RigGraph,
    pub clip: Option<&'a Clip>,
    pub lint: Option<&'a LintReport>,
    pub requested_path: PathBuf,
}

/// Export context for 2D rigs and clips.
pub struct ExportContext2D<'a> {
    pub rig: &'a Rig2D,
    pub clip: Option<&'a Clip2D>,
    pub lint: Option<&'a LintReport>,
    pub requested_path: PathBuf,
}

pub trait ExporterAddon: Send + Sync {
    fn id(&self) -> &str;
    /// File suffixes handled by this exporter for 3D rigs (e.g., `[".mjcf", ".xml"]` or `[".ue.glb"]`).
    fn extensions(&self) -> &[&str];
    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String>;

    /// File suffixes handled by this exporter for 2D rigs (e.g., `[".spine.json"]`, `[".godot2d.tscn"]`).
    fn extensions_2d(&self) -> &[&str] {
        &[]
    }

    /// Export a 2D rig/clip. Default implementation returns an unsupported error.
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err(format!(
            "exporter '{}' does not support 2D export for '{}'",
            self.id(),
            ctx.requested_path.display()
        ))
    }
}

pub trait RigProfileAddon: Send + Sync {
    fn id(&self) -> &str;
    fn description(&self) -> &str;
    fn validate(&self, rig: &RigGraph) -> LintReport;
}

pub trait LintRuleAddon: Send + Sync {
    fn id(&self) -> &str;
    fn check(&self, rig: &RigGraph, clip: Option<&Clip>) -> LintReport;

    fn check_2d(&self, _rig: &Rig2D, _clip: Option<&Clip2D>) -> LintReport {
        LintReport::default()
    }
}

/// Top-level Forma-style addon trait implemented by `bonedry-robotics`, `bonedry-ue`, etc.
pub trait BoneDryAddon: Send + Sync {
    fn manifest(&self) -> AddonManifest;
    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        Vec::new()
    }
    fn rig_profiles(&self) -> Vec<Box<dyn RigProfileAddon>> {
        Vec::new()
    }
    fn lint_rules(&self) -> Vec<Box<dyn LintRuleAddon>> {
        Vec::new()
    }
}
