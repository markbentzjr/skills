//! Inspection JSON telemetry and multi-format export dispatch for [`BoneDryEngine`].

use crate::engine::{BoneDryEngine, LastTelemetry};
use bonedry_core::{ExportArtifact, ExportContext, ExportContext2D, SceneDomain};
use bonedry_render::{render_balance_telemetry_sheet_png, render_rig_telemetry_sheet_png};
use std::path::{Path, PathBuf};

impl BoneDryEngine {
    pub fn export_paths(
        &mut self,
        paths: &[PathBuf],
        base_dir: Option<&Path>,
    ) -> Result<Vec<String>, String> {
        if self.store.current.active_domain == SceneDomain::D2 {
            let rig = self
                .store
                .current
                .rig_2d
                .clone()
                .ok_or("no active 2D rig to export")?;
            let clip = self
                .store
                .current
                .active_clip_2d
                .as_ref()
                .and_then(|k| self.store.current.clips_2d.get(k))
                .cloned();
            let lint = self.last_lint.clone();
            let mut all_arts = Vec::new();
            for p in paths {
                let full = match base_dir {
                    Some(bd) if p.is_relative() => bd.join(p),
                    _ => p.clone(),
                };
                let ctx = ExportContext2D {
                    rig: &rig,
                    clip: clip.as_deref(),
                    lint: lint.as_ref(),
                    requested_path: full,
                };
                all_arts.extend(self.registry.export_2d(&ctx)?);
            }
            let mut written = Vec::with_capacity(all_arts.len());
            for art in all_arts {
                written.push(self.write_artifact(art)?);
            }
            return Ok(written);
        }

        let rig = self
            .store
            .current
            .rig
            .clone()
            .ok_or("no active rig to export")?;
        let clip = self
            .store
            .current
            .active_clip
            .as_ref()
            .and_then(|k| self.store.current.clips.get(k))
            .cloned();
        let lint = self.last_lint.clone();

        let mut all_arts = Vec::new();
        for p in paths {
            let full = match base_dir {
                Some(bd) if p.is_relative() => bd.join(p),
                _ => p.clone(),
            };
            if full.to_string_lossy().ends_with(".telemetry.png") {
                if let (Some(c), Some(tel)) = (clip.as_deref(), self.last_telemetry.as_ref()) {
                    let bytes = match tel {
                        LastTelemetry::Balance(primary_tel, scenarios) => {
                            render_balance_telemetry_sheet_png(&rig, c, primary_tel, scenarios)
                        }
                        LastTelemetry::Rig(primary_tel, scenarios) => {
                            render_rig_telemetry_sheet_png(&rig, c, primary_tel, scenarios)
                        }
                    };
                    all_arts.push(ExportArtifact {
                        path: full,
                        bytes,
                        mime: "image/png".to_string(),
                    });
                    continue;
                }
            }
            let ctx = ExportContext {
                rig: &rig,
                clip: clip.as_deref(),
                lint: lint.as_ref(),
                requested_path: full,
            };
            all_arts.extend(self.registry.export(&ctx)?);
        }
        let mut written = Vec::with_capacity(all_arts.len());
        for art in all_arts {
            written.push(self.write_artifact(art)?);
        }
        Ok(written)
    }

    pub fn inspect_json(&self) -> serde_json::Value {
        if self.store.current.active_domain == SceneDomain::D2 {
            let rig_info = self.store.current.rig_2d.as_ref().map(|rig| {
                let links: Vec<_> = rig
                    .links
                    .iter()
                    .map(|l| {
                        serde_json::json!({
                            "name": l.name,
                            "static": l.is_static,
                            "mass_kg": l.inertial.mass,
                            "area_m2": l.inertial.area,
                            "com_local": l.inertial.com_local.to_array(),
                            "inertia_z": l.inertial.inertia_z,
                            "z_order": l.z_order,
                            "colliders": l.colliders.len(),
                        })
                    })
                    .collect();
                let joints: Vec<_> = rig
                    .joints
                    .iter()
                    .map(|j| {
                        serde_json::json!({
                            "name": j.name,
                            "parent": rig.links[j.parent.0].name,
                            "child": rig.links[j.child.0].name,
                            "loop_closure": j.is_loop_closure,
                        })
                    })
                    .collect();
                serde_json::json!({
                    "name": rig.name,
                    "ppu": rig.ppu,
                    "gravity": rig.gravity.to_array(),
                    "ground_y": rig.ground_y,
                    "total_mass_kg": rig.total_mass(),
                    "links": links,
                    "joints": joints,
                    "equalities": rig.equalities.len(),
                    "ik_constraints": rig.ik_constraints.len(),
                    "path_constraints": rig.path_constraints.len(),
                    "skinned_meshes": rig.skinned_meshes.len(),
                    "sockets": rig.sockets.len(),
                    "cloths": rig.cloths.len(),
                })
            });
            let clips: Vec<_> = self
                .store
                .current
                .clips_2d
                .values()
                .map(|c| {
                    serde_json::json!({
                        "name": c.name,
                        "duration": c.duration,
                        "fps": c.fps,
                        "frames": c.num_frames(),
                        "looped": c.looped,
                        "max_loop_residual_m": c.max_loop_residual_m,
                        "events": c.events.len(),
                        "hitboxes": c.hitboxes.len(),
                        "packed_clips": c.packed_clips.len(),
                    })
                })
                .collect();
            return serde_json::json!({
                "domain": "2d",
                "rig": rig_info,
                "clips": clips,
                "checkpoints": self.store.checkpoint_names(),
                "addons": self.registry.manifests(),
            });
        }

        let rig_info = self.store.current.rig.as_ref().map(|rig| {
            let links: Vec<_> = rig
                .links
                .iter()
                .map(|l| {
                    serde_json::json!({
                        "name": l.name,
                        "static": l.is_static,
                        "mass_kg": l.inertial.mass,
                        "com_local": l.inertial.com_local.to_array(),
                        "diag_inertia": l.inertial.diag_inertia.to_array(),
                        "watertight": l.inertial.watertight,
                        "collision_hulls": l.collision_hulls.len(),
                        "lods": l.lod_meshes.iter().map(|(lvl, _)| *lvl).collect::<Vec<_>>()
                    })
                })
                .collect();
            let joints: Vec<_> = rig
                .joints
                .iter()
                .map(|j| {
                    serde_json::json!({
                        "name": j.name,
                        "parent": rig.links[j.parent.0].name,
                        "child": rig.links[j.child.0].name,
                        "loop_closure": j.is_loop_closure
                    })
                })
                .collect();
            serde_json::json!({
                "name": rig.name,
                "total_mass_kg": rig.total_mass(),
                "links": links,
                "joints": joints,
                "equalities": rig.equalities.len(),
                "pistons": rig.pistons.len(),
                "tendons": rig.tendons.len(),
                "sockets": rig.sockets.len(),
                "cloths": rig.cloths.len(),
            })
        });

        let clips: Vec<_> = self
            .store
            .current
            .clips
            .values()
            .map(|c| {
                serde_json::json!({
                    "name": c.name,
                    "duration": c.duration,
                    "fps": c.fps,
                    "frames": c.num_frames(),
                    "events": c.events.len(),
                    "hitboxes": c.hitboxes.len(),
                    "packed_clips": c.packed_clips.len(),
                    "looped": c.looped,
                    "max_loop_residual_m": c.max_loop_residual_m
                })
            })
            .collect();

        serde_json::json!({
            "rig": rig_info,
            "clips": clips,
            "checkpoints": self.store.checkpoint_names(),
            "addons": self.registry.manifests()
        })
    }
}
