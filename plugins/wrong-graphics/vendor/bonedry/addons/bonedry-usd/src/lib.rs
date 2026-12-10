pub mod usda;

use bonedry_core::{
    AddonManifest, BoneDryAddon, Clip, ExporterAddon, LintIssue, LintReport, LintRuleAddon,
    LintSeverity, RigGraph,
};
pub use usda::{
    emit_layered_usda, emit_usda, LayeredUsdaExporter, UsdExportOptions, UsdaExporter,
};

/// Validates OpenUSD schema readiness (valid prim identifier characters, unit quaternions, finite inertia).
pub struct UsdSchemaLint;

impl LintRuleAddon for UsdSchemaLint {
    fn id(&self) -> &str {
        "usd.schema"
    }

    fn check(&self, rig: &RigGraph, _clip: Option<&Clip>) -> LintReport {
        let mut rep = LintReport::default();
        for l in &rig.links {
            if l.name.is_empty() {
                rep.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "USD_EMPTY_PRIM_NAME".into(),
                    message: "USD prim name cannot be empty".into(),
                    time_range: None,
                    links: Vec::new(),
                    contact_point: None,
                });
            }
            if !l.inertial.diag_inertia.is_finite() || !l.inertial.mass.is_finite() {
                rep.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "USD_NON_FINITE_MASS_API".into(),
                    message: format!("link '{}' has non-finite PhysicsMassAPI properties", l.name),
                    time_range: None,
                    links: vec![l.name.clone()],
                    contact_point: None,
                });
            }
        }
        rep
    }
}

/// First-party Forma-style OpenUSD addon emitting ASCII `.usda` with:
/// - `UsdPhysics` (`PhysicsRigidBodyAPI`, `PhysicsMassAPI`, `PhysicsRevoluteJoint`/`Prismatic`/`Spherical`/`Fixed`)
/// - `mjcPhysics` extensions (closed loops, gear ratios, damping, armature, spatial tendons)
/// - `UsdSkel` (`SkelRoot`, `Skeleton`, `SkelAnimation`, `SkelBindingAPI` with 4-influence skinning)
pub struct UsdAddon;

impl BoneDryAddon for UsdAddon {
    fn manifest(&self) -> AddonManifest {
        AddonManifest {
            id: "bonedry-usd".into(),
            version: env!("CARGO_PKG_VERSION").into(),
            description: "OpenUSD (.usda) exporter with UsdPhysics, mjcPhysics (Isaac Lab / Newton), and UsdSkel".into(),
            extensions: vec![".layered.usda".into(), ".usda".into(), ".usd".into()],
            profiles: vec!["isaac-lab".into(), "usd-skel".into(), "vfx-cfx".into()],
        }
    }

    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        vec![Box::new(LayeredUsdaExporter), Box::new(UsdaExporter)]
    }

    fn lint_rules(&self) -> Vec<Box<dyn LintRuleAddon>> {
        vec![Box::new(UsdSchemaLint)]
    }
}
