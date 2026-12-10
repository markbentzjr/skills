//! 3D Cloth, Combat, Traversal, Quadruped, Ragdoll, Synced Duel, Facial, Retarget & State-Machine DSL Dispatch.

use crate::engine::{get_kw, get_pos_or_kw, BoneDryEngine, RuntimeVal};
use bonedry_core::dsl::{CallExpr, Value};
use bonedry_core::{
    AnimEvent, Clip, ClothGarment3D, ClothMaterial, GroomCurves3D, HitboxKind, HitboxWindow3D,
    RigGraph, RootMotionMode, StateMachineSpec, StateNodeSpec, StateTransitionSpec, Vec3,
};
use bonedry_lint::LintConfig;
use bonedry_motion::{
    apply_additive_layer_3d, apply_blink_cycle_3d, apply_foot_lock_3d, apply_hitstop_3d,
    apply_jiggle_bone_3d, apply_lip_sync_3d, apply_look_at_3d, apply_motion_polish_3d,
    apply_root_motion_3d, apply_squash_stretch_3d, apply_stepped_3d, apply_two_hand_grip_3d,
    clean_mocap_3d, compose_pair_scene_3d, generate_actuate, generate_crouch_walk_3d,
    generate_dodge_roll_3d, generate_hit_react_3d, generate_idle_breathe_3d, generate_jump_arc_3d,
    generate_quadruped_gait_3d, generate_ragdoll_death_3d, generate_run_cycle_3d,
    generate_strafe_pack_3d, generate_swing_attack_3d, mirror_clip_3d, retarget_clip_3d,
    CleanMocapConfig,
};
use bonedry_solve::{simulate_cloth_3d, simulate_grooms_3d, ClothSim3DConfig, XpbdConfig};
use std::collections::HashMap;

pub(crate) fn is_gamedev_3d_op(name: &str) -> bool {
    matches!(
        name,
        "cloth_cape"
            | "cloth_skirt"
            | "cloth_panel"
            | "cloth_hair"
            | "cloth_sim"
            | "idle_breathe"
            | "run_cycle"
            | "swing_attack"
            | "hit_react"
            | "mirror_clip"
            | "additive_layer"
            | "root_motion"
            | "event"
            | "hitbox"
            | "pack_clips"
            | "look_at"
            | "two_hand_grip"
            | "jump_arc"
            | "dodge_roll"
            | "crouch_walk"
            | "strafe_pack"
            | "quadruped_gait"
            | "state_machine"
            | "retarget"
            | "foot_lock"
            | "polish_motion"
            | "ragdoll_death"
            | "pair_scene"
            | "blink_cycle"
            | "lip_sync"
            | "clean_mocap"
            | "stepped"
            | "squash_stretch"
            | "hitstop"
            | "jiggle_bone"
            | "groom_curves"
            | "shutter"
    )
}

impl BoneDryEngine {
    #[inline(never)]
    pub(crate) fn eval_gamedev_call_3d(
        &self,
        call: &CallExpr,
        input: RuntimeVal,
        env: &HashMap<String, RuntimeVal>,
        sc: f64,
    ) -> Result<RuntimeVal, String> {
        let units_scale = &sc;
        match call.name.as_str() {
            "cloth_cape" => {
                let RuntimeVal::Rig(mut rig) = input else {
                    return Err("cloth_cape() requires a 3D rig input".into());
                };
                let name = get_pos_or_kw(&call.args, 0, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("cape")
                    .to_string();
                let attach_name = get_kw(&call.args, "attach")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("chest");
                let attach_id = rig
                    .link_id(attach_name)
                    .or_else(|| rig.link_id("spine"))
                    .or_else(|| rig.link_id("torso"))
                    .unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let default_collar = rig.links[attach_id.0]
                    .bone_tail_local
                    .map(|tail| attach_tf.transform_point(tail * 0.85) + Vec3::new(-0.09, 0.0, 0.0))
                    .unwrap_or(attach_tf.pos + Vec3::new(-0.09, 0.0, 0.14));
                let sc = *units_scale;
                let collar = get_kw(&call.args, "at")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .map(|p| p * sc)
                    .unwrap_or(default_collar);
                let width_top = get_kw(&call.args, "width_top")
                    .or_else(|| get_kw(&call.args, "width"))
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.36)
                    * sc;
                let width_bottom = get_kw(&call.args, "width_bottom")
                    .or_else(|| get_kw(&call.args, "flare"))
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(width_top * 1.65)
                    * sc;
                let length = get_kw(&call.args, "length")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.95)
                    * sc;
                let cols = get_kw(&call.args, "cols")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(7.0) as usize;
                let rows = get_kw(&call.args, "rows")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(10.0) as usize;
                let col_v = get_kw(&call.args, "color")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(0.76, 0.16, 0.18));
                let mat_name = get_kw(&call.args, "material")
                    .or_else(|| get_kw(&call.args, "preset"))
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("cape");
                let mut mat = ClothMaterial::from_preset(mat_name);
                if let Some(d) = get_kw(&call.args, "drag").map(|v| v.as_f64()).transpose()? {
                    mat.drag = d.max(0.0);
                }
                if let Some(b) = get_kw(&call.args, "bend").map(|v| v.as_f64()).transpose()? {
                    mat.bend_compliance = b.max(1e-4);
                }
                rig.cloths.retain(|c| c.name != name);
                rig.cloths.push(ClothGarment3D::make_cape_3d(
                    name,
                    attach_id,
                    attach_tf,
                    collar,
                    width_top,
                    width_bottom,
                    length,
                    cols,
                    rows,
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_skirt" => {
                let RuntimeVal::Rig(mut rig) = input else {
                    return Err("cloth_skirt() requires a 3D rig input".into());
                };
                let name = get_pos_or_kw(&call.args, 0, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("skirt")
                    .to_string();
                let attach_name = get_kw(&call.args, "attach")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("pelvis");
                let attach_id = rig.link_id(attach_name).unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let sc = *units_scale;
                let waist = get_kw(&call.args, "at")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos);
                let radius = get_kw(&call.args, "radius")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.17)
                    * sc;
                let flare = get_kw(&call.args, "flare")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(radius * 1.9)
                    * sc;
                let length = get_kw(&call.args, "length")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.48)
                    * sc;
                let segs = get_kw(&call.args, "segs")
                    .or_else(|| get_kw(&call.args, "cols"))
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(16.0) as usize;
                let rows = get_kw(&call.args, "rows")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(7.0) as usize;
                let col_v = get_kw(&call.args, "color")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(0.24, 0.44, 0.78));
                let mat_name = get_kw(&call.args, "material")
                    .or_else(|| get_kw(&call.args, "preset"))
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("cotton");
                let mat = ClothMaterial::from_preset(mat_name);
                rig.cloths.retain(|c| c.name != name);
                rig.cloths.push(ClothGarment3D::make_skirt_3d(
                    name,
                    attach_id,
                    attach_tf,
                    waist,
                    radius,
                    flare,
                    length,
                    segs,
                    rows,
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_panel" => {
                let RuntimeVal::Rig(mut rig) = input else {
                    return Err("cloth_panel() requires a 3D rig input".into());
                };
                let name = get_pos_or_kw(&call.args, 0, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("banner")
                    .to_string();
                let attach_name = get_kw(&call.args, "attach")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or(&rig.links[rig.root.0].name)
                    .to_string();
                let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let sc = *units_scale;
                let at = get_kw(&call.args, "at")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos + Vec3::new(0.0, 0.0, 1.0));
                let width = get_kw(&call.args, "width")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.6)
                    * sc;
                let height = get_kw(&call.args, "height")
                    .or_else(|| get_kw(&call.args, "length"))
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.8)
                    * sc;
                let cols = get_kw(&call.args, "cols")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(8.0) as usize;
                let rows = get_kw(&call.args, "rows")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(10.0) as usize;
                let col_v = get_kw(&call.args, "color")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(0.86, 0.62, 0.18));
                let mat_name = get_kw(&call.args, "material")
                    .or_else(|| get_kw(&call.args, "preset"))
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("cotton");
                let mat = ClothMaterial::from_preset(mat_name);
                rig.cloths.retain(|c| c.name != name);
                rig.cloths.push(ClothGarment3D::make_panel_3d(
                    name,
                    attach_id,
                    attach_tf,
                    at,
                    width,
                    height,
                    cols,
                    rows,
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_hair" => {
                let RuntimeVal::Rig(mut rig) = input else {
                    return Err("cloth_hair() requires a 3D rig input".into());
                };
                let name = get_pos_or_kw(&call.args, 0, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("ponytail")
                    .to_string();
                let attach_name = get_kw(&call.args, "attach")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("head")
                    .to_string();
                let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let sc = *units_scale;
                let root_w = get_kw(&call.args, "at")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos + Vec3::new(-0.08 * sc, 0.0, 0.06 * sc));
                let width = get_kw(&call.args, "width")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.14)
                    * sc;
                let length = get_kw(&call.args, "length")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.45)
                    * sc;
                let cols = get_kw(&call.args, "cols")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(4.0) as usize;
                let rows = get_kw(&call.args, "rows")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(7.0) as usize;
                let col_v = get_kw(&call.args, "color")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(0.24, 0.16, 0.10));
                rig.cloths.retain(|c| c.name != name);
                rig.cloths.push(ClothGarment3D::make_hair_3d(
                    name,
                    attach_id,
                    attach_tf,
                    root_w,
                    width,
                    length,
                    cols,
                    rows,
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    ClothMaterial::hair(),
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_sim" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = input
                else {
                    return Err("cloth_sim() must follow a 3D clip stage".into());
                };
                if clip.is_none() && !actuates.is_empty() {
                    clip = Some(generate_actuate(
                        &rig,
                        name.clone(),
                        duration,
                        fps,
                        looped,
                        &actuates,
                        XpbdConfig::default(),
                    ));
                }
                let mut cfg = ClothSim3DConfig::default();
                if let Some(g) = get_kw(&call.args, "gravity").map(|v| v.as_vec3()).transpose()? {
                    cfg.gravity = g;
                }
                if let Some(w) = get_kw(&call.args, "wind").map(|v| v.as_vec3()).transpose()? {
                    cfg.wind = w;
                }
                if let Some(ga) = get_kw(&call.args, "gust").map(|v| v.as_f64()).transpose()? {
                    cfg.gust_amp = ga;
                }
                if let Some(gh) = get_kw(&call.args, "gust_hz").map(|v| v.as_f64()).transpose()? {
                    cfg.gust_hz = gh;
                }
                if let Some(s) = get_kw(&call.args, "substeps").map(|v| v.as_f64()).transpose()? {
                    cfg.substeps = (s as usize).clamp(1, 32);
                }
                if let Some(it) = get_kw(&call.args, "iterations").map(|v| v.as_f64()).transpose()? {
                    cfg.iterations = (it as usize).clamp(1, 24);
                }
                if let Some(cb) = get_kw(&call.args, "collide_body").map(|v| v.as_bool()).transpose()? {
                    cfg.collide_body = cb;
                }
                if let Some(ref mut c) = clip {
                    if !rig.cloths.is_empty() {
                        simulate_cloth_3d(&rig, c, &cfg);
                    }
                    if !rig.grooms.is_empty() {
                        c.groom_tracks = simulate_grooms_3d(&rig, c, &cfg);
                    }
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "idle_breathe" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("idle_breathe() must follow animate()".into());
                };
                let amp = get_kw(&call.args, "amp")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(1.0);
                let c = generate_idle_breathe_3d(&rig, name.clone(), duration, fps, amp);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "run_cycle" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("run_cycle() must follow animate()".into());
                };
                let speed = get_kw(&call.args, "speed")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(3.2);
                let stride = get_kw(&call.args, "stride")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(1.25)
                    * sc;
                let c = generate_run_cycle_3d(&rig, name.clone(), fps, speed, stride);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "swing_attack" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("swing_attack() must follow animate()".into());
                };
                let arm = get_kw(&call.args, "arm")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("right");
                let damage = get_kw(&call.args, "damage")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(25.0);
                let radius = get_kw(&call.args, "radius")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.22)
                    * sc;
                let c = generate_swing_attack_3d(&rig, name.clone(), duration, fps, arm, damage, radius);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "hit_react" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("hit_react() must follow animate()".into());
                };
                let dir = get_kw(&call.args, "dir")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(-1.0, 0.0, 0.0));
                let strength = get_kw(&call.args, "strength")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(1.0);
                let c = generate_hit_react_3d(&rig, name.clone(), duration, fps, dir, strength);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "mirror_clip" => {
                let finalized = self.finalize_val(input);
                let (rig, src_clip, lc) = match finalized {
                    RuntimeVal::ClipBuilder {
                        rig,
                        clip: Some(c),
                        lint_cfg: lc,
                        ..
                    } => (rig, c, lc),
                    _ => {
                        let cname = get_pos_or_kw(&call.args, 0, "clip")
                            .ok_or("mirror_clip() requires a clip input or clip variable name")?
                            .as_str()?;
                        match env.get(cname) {
                            Some(RuntimeVal::ClipBuilder {
                                rig,
                                clip: Some(c),
                                lint_cfg: lc,
                                ..
                            }) => (rig.clone(), c.clone(), lc.clone()),
                            _ => return Err(format!("mirror_clip(): 3D clip '{cname}' not found")),
                        }
                    }
                };
                let out_name = get_kw(&call.args, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .map(ToOwned::to_owned)
                    .unwrap_or_else(|| format!("{}_mirrored", src_clip.name));
                let mirrored = mirror_clip_3d(&rig, &src_clip, out_name.clone());
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: out_name,
                    duration: mirrored.duration,
                    fps: mirrored.fps,
                    looped: mirrored.looped,
                    actuates: Vec::new(),
                    clip: Some(mirrored),
                    lint_cfg: lc,
                })
            }

            "additive_layer" => {
                let finalized = self.finalize_val(input);
                let (rig, base_clip, overlay_clip, lc) = match finalized {
                    RuntimeVal::ClipBuilder {
                        rig,
                        clip: Some(base_c),
                        lint_cfg: lc,
                        ..
                    } => {
                        let ov_name = get_pos_or_kw(&call.args, 0, "overlay")
                            .ok_or("additive_layer() requires overlay clip name")?
                            .as_str()?;
                        let ov_c = match env.get(ov_name) {
                            Some(RuntimeVal::ClipBuilder { clip: Some(c), .. }) => c.clone(),
                            _ => return Err(format!("additive_layer(): 3D clip '{ov_name}' not found")),
                        };
                        (rig, base_c, ov_c, lc)
                    }
                    _ => {
                        let base_name = get_pos_or_kw(&call.args, 0, "base")
                            .ok_or("additive_layer() requires base clip name")?
                            .as_str()?;
                        let ov_name = get_pos_or_kw(&call.args, 1, "overlay")
                            .ok_or("additive_layer() requires overlay clip name")?
                            .as_str()?;
                        let (rig, base_c, lc) = match env.get(base_name) {
                            Some(RuntimeVal::ClipBuilder {
                                rig,
                                clip: Some(c),
                                lint_cfg: lc,
                                ..
                            }) => (rig.clone(), c.clone(), lc.clone()),
                            _ => return Err(format!("additive_layer(): 3D clip '{base_name}' not found")),
                        };
                        let ov_c = match env.get(ov_name) {
                            Some(RuntimeVal::ClipBuilder { clip: Some(c), .. }) => c.clone(),
                            _ => return Err(format!("additive_layer(): 3D clip '{ov_name}' not found")),
                        };
                        (rig, base_c, ov_c, lc)
                    }
                };
                let mask_names: Vec<String> = match get_kw(&call.args, "mask") {
                    Some(v) => v
                        .as_list()?
                        .iter()
                        .map(|x| x.as_str().map(ToOwned::to_owned))
                        .collect::<Result<Vec<_>, _>>()?,
                    None => Vec::new(),
                };
                let mut mask_ids = Vec::with_capacity(mask_names.len());
                for bn in &mask_names {
                    if let Some(lid) = rig.link_id(bn) {
                        mask_ids.push(lid);
                    } else {
                        return Err(format!("additive_layer(): unknown bone '{bn}'"));
                    }
                }
                let weight = get_kw(&call.args, "weight")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(1.0);
                let out_name = get_kw(&call.args, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .map(ToOwned::to_owned)
                    .unwrap_or_else(|| format!("{}_{}", base_clip.name, overlay_clip.name));
                let layered = apply_additive_layer_3d(
                    &rig,
                    &base_clip,
                    &overlay_clip,
                    &mask_ids,
                    weight,
                    out_name.clone(),
                );
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: out_name,
                    duration: layered.duration,
                    fps: layered.fps,
                    looped: layered.looped,
                    actuates: Vec::new(),
                    clip: Some(layered),
                    lint_cfg: lc,
                })
            }

            "root_motion" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("root_motion() must follow a 3D clip stage".into());
                };
                let mode = match get_pos_or_kw(&call.args, 0, "mode")
                    .map(|v| v.as_str())
                    .transpose()?
                {
                    None | Some("extract") => RootMotionMode::Extract,
                    Some("in_place") | Some("inplace") => RootMotionMode::InPlace,
                    Some("none") => RootMotionMode::None,
                    Some(o) => return Err(format!("invalid root_motion mode '{o}'")),
                };
                if let Some(ref mut c) = clip {
                    apply_root_motion_3d(&rig, c, mode);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "event" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("event() must follow a 3D clip stage".into());
                };
                let time = get_kw(&call.args, "at")
                    .or_else(|| get_kw(&call.args, "time"))
                    .ok_or("event() requires at=<seconds>")?
                    .as_f64()?;
                let ev_name = get_pos_or_kw(&call.args, 0, "name")
                    .ok_or("event() requires name")?
                    .as_str()?
                    .to_string();
                let value = get_kw(&call.args, "value")
                    .map(|v| v.as_str().map(ToOwned::to_owned))
                    .transpose()?;
                if let Some(ref mut c) = clip {
                    c.events.push(AnimEvent {
                        time,
                        name: ev_name,
                        value,
                    });
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "hitbox" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("hitbox() must follow a 3D clip stage".into());
                };
                let hb_name = get_pos_or_kw(&call.args, 0, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("hitbox")
                    .to_string();
                let bone_name = get_kw(&call.args, "bone")
                    .or_else(|| get_kw(&call.args, "parent"))
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or(&rig.links[rig.root.0].name)
                    .to_string();
                let bone = rig
                    .link_id(&bone_name)
                    .ok_or_else(|| format!("hitbox '{hb_name}': unknown bone '{bone_name}'"))?;
                let start_time = get_kw(&call.args, "from")
                    .or_else(|| get_kw(&call.args, "start"))
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.0);
                let end_time = get_kw(&call.args, "to")
                    .or_else(|| get_kw(&call.args, "end"))
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(duration);
                let local_offset = get_kw(&call.args, "at")
                    .or_else(|| get_kw(&call.args, "offset"))
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::ZERO)
                    * sc;
                let radius = get_kw(&call.args, "radius")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.20)
                    * sc;
                let damage = get_kw(&call.args, "damage")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(20.0);
                let kind = match get_kw(&call.args, "kind").map(|v| v.as_str()).transpose()? {
                    None | Some("hitbox") | Some("attack") => HitboxKind::Hitbox,
                    Some("hurtbox") => HitboxKind::Hurtbox,
                    Some("iframe") | Some("i_frame") | Some("invuln") => HitboxKind::IFrame,
                    Some(o) => return Err(format!("invalid hitbox kind '{o}'")),
                };
                if let Some(ref mut c) = clip {
                    c.hitboxes.push(HitboxWindow3D {
                        name: hb_name,
                        kind,
                        bone,
                        local_offset,
                        radius,
                        start_time,
                        end_time,
                        damage,
                    });
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "pack_clips" => {
                let finalized = self.finalize_val(input);
                let list_val = get_pos_or_kw(&call.args, 0, "clips")
                    .ok_or("pack_clips() requires a list of clips, e.g. pack_clips([idle, walk, run])")?
                    .as_list()?;
                let mut gathered: Vec<(RigGraph, Clip, LintConfig)> = Vec::new();
                if let RuntimeVal::ClipBuilder {
                    rig,
                    clip: Some(c),
                    lint_cfg: lc,
                    ..
                } = finalized
                {
                    gathered.push((rig, c, lc));
                }
                for item in list_val {
                    let cname = item.as_str()?;
                    match env.get(cname) {
                        Some(RuntimeVal::ClipBuilder {
                            rig,
                            clip: Some(c),
                            lint_cfg: lc,
                            ..
                        }) => gathered.push((rig.clone(), c.clone(), lc.clone())),
                        _ => return Err(format!("pack_clips(): 3D clip '{cname}' not found")),
                    }
                }
                if gathered.is_empty() {
                    return Err("pack_clips(): at least one clip is required".into());
                }
                let (rig, mut primary, lc) = gathered.remove(0);
                for (_, extra, _) in gathered {
                    primary.packed_clips.push(extra);
                }
                let pname = primary.name.clone();
                let pdur = primary.duration;
                let pfps = primary.fps;
                let ploop = primary.looped;
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: pname,
                    duration: pdur,
                    fps: pfps,
                    looped: ploop,
                    actuates: Vec::new(),
                    clip: Some(primary),
                    lint_cfg: lc,
                })
            }

            "look_at" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("look_at() must follow a 3D clip stage".into());
                };
                let target = get_pos_or_kw(&call.args, 0, "target")
                    .ok_or("look_at() requires target=(x,y,z)")?
                    .as_vec3()?
                    * sc;
                let weight = get_kw(&call.args, "weight")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(1.0);
                if let Some(ref mut c) = clip {
                    apply_look_at_3d(&rig, c, target, weight);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "two_hand_grip" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("two_hand_grip() must follow a 3D clip stage".into());
                };
                let prop = get_pos_or_kw(&call.args, 0, "prop")
                    .map(|v| v.as_str())
                    .transpose()?;
                let arm = get_kw(&call.args, "arm")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("left");
                if let Some(ref mut c) = clip {
                    apply_two_hand_grip_3d(&rig, c, prop, arm);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "jump_arc" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("jump_arc() must follow animate()".into());
                };
                let height = get_kw(&call.args, "height")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.65)
                    * sc;
                let forward = get_kw(&call.args, "forward")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.60)
                    * sc;
                let c = generate_jump_arc_3d(&rig, name.clone(), duration, fps, height, forward);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "dodge_roll" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("dodge_roll() must follow animate()".into());
                };
                let dir = get_kw(&call.args, "dir")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::X);
                let dist = get_kw(&call.args, "distance")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(1.35)
                    * sc;
                let c = generate_dodge_roll_3d(&rig, name.clone(), duration, fps, dir, dist);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "crouch_walk" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("crouch_walk() must follow animate()".into());
                };
                let speed = get_kw(&call.args, "speed")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.75);
                let stride = get_kw(&call.args, "stride")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.55)
                    * sc;
                let c = generate_crouch_walk_3d(&rig, name.clone(), fps, speed, stride);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "strafe_pack" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("strafe_pack() must follow animate()".into());
                };
                let speed = get_kw(&call.args, "speed")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(1.4);
                let stride = get_kw(&call.args, "stride")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.85)
                    * sc;
                let eight_way = get_kw(&call.args, "eight_way")
                    .map(|v| v.as_bool())
                    .transpose()?
                    .unwrap_or(false);
                let c = generate_strafe_pack_3d(&rig, name.clone(), fps, speed, stride, eight_way);
                let pname = c.name.clone();
                let pdur = c.duration;
                let ploop = c.looped;
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: pname,
                    duration: pdur,
                    fps,
                    looped: ploop,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "quadruped_gait" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    lint_cfg: lc,
                    ..
                } = input
                else {
                    return Err("quadruped_gait() must follow animate()".into());
                };
                let gait = get_pos_or_kw(&call.args, 0, "gait")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("gallop");
                let speed = get_kw(&call.args, "speed")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(4.2);
                let c = generate_quadruped_gait_3d(&rig, name.clone(), duration, fps, gait, speed);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(c),
                    lint_cfg: lc,
                })
            }

            "state_machine" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("state_machine() must follow a 3D clip/pack stage".into());
                };
                let sm_name = get_kw(&call.args, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("LocomotionSM")
                    .to_string();
                if let Some(ref mut c) = clip {
                    let all = c.all_clips();
                    let states: Vec<StateNodeSpec> = all
                        .iter()
                        .enumerate()
                        .map(|(i, cl)| StateNodeSpec {
                            name: cl.name.clone(),
                            clip_name: cl.name.clone(),
                            looped: cl.looped,
                            position: [180.0 * (i as f32), if i % 2 == 0 { 0.0 } else { 120.0 }],
                        })
                        .collect();
                    let entry = get_kw(&call.args, "entry")
                        .map(|v| v.as_str())
                        .transpose()?
                        .map(ToOwned::to_owned)
                        .unwrap_or_else(|| {
                            states
                                .first()
                                .map(|s| s.name.clone())
                                .unwrap_or_else(|| c.name.clone())
                        });
                    let mut transitions = Vec::new();
                    if let Some(tlist) = get_kw(&call.args, "transitions") {
                        for item in tlist.as_list()? {
                            if let Value::Tuple(tup) = item {
                                if tup.len() >= 2 {
                                    let from = tup[0].as_str()?.to_string();
                                    let to = tup[1].as_str()?.to_string();
                                    let blend_s = tup.get(2).and_then(|v| v.as_f64().ok()).unwrap_or(0.15);
                                    let cond = tup
                                        .get(3)
                                        .and_then(|v| v.as_str().ok())
                                        .unwrap_or("")
                                        .to_string();
                                    let exit_time = tup.get(4).and_then(|v| v.as_f64().ok());
                                    transitions.push(StateTransitionSpec {
                                        from,
                                        to,
                                        blend_s,
                                        condition: cond,
                                        exit_time,
                                    });
                                }
                            }
                        }
                    }
                    c.state_machine = Some(StateMachineSpec {
                        name: sm_name,
                        entry_state: entry,
                        states,
                        transitions,
                    });
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "retarget" => {
                // Supports `dst_rig | retarget(src_clip, foot_lock=true)` OR `retarget(src_clip, to=dst_rig)`
                let (dst_rig, src_name) = match input {
                    RuntimeVal::Rig(r) => {
                        let sn = get_pos_or_kw(&call.args, 0, "clip")
                            .ok_or("retarget() requires source clip variable name")?
                            .as_str()?;
                        (r, sn)
                    }
                    _ => {
                        let sn = get_pos_or_kw(&call.args, 0, "clip")
                            .ok_or("retarget() requires source clip variable name")?
                            .as_str()?;
                        let dn = get_kw(&call.args, "to")
                            .ok_or("retarget() requires destination rig (pipe `dst_rig | retarget(clip)` or `to=dst_rig`)")?
                            .as_str()?;
                        let r = match env.get(dn) {
                            Some(RuntimeVal::Rig(r)) => r.clone(),
                            _ => return Err(format!("retarget(): 3D target rig '{dn}' not found")),
                        };
                        (r, sn)
                    }
                };
                let (src_rig, src_clip) = match env.get(src_name) {
                    Some(RuntimeVal::ClipBuilder { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                    _ => return Err(format!("retarget(): 3D source clip '{src_name}' not found")),
                };
                let foot_lock = get_kw(&call.args, "foot_lock")
                    .map(|v| v.as_bool())
                    .transpose()?
                    .unwrap_or(true);
                let out_name = get_kw(&call.args, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .map(ToOwned::to_owned)
                    .unwrap_or_else(|| format!("{}_retargeted", src_clip.name));
                let retargeted = retarget_clip_3d(&src_rig, &src_clip, &dst_rig, out_name.clone(), foot_lock);
                Ok(RuntimeVal::ClipBuilder {
                    rig: dst_rig,
                    name: out_name,
                    duration: retargeted.duration,
                    fps: retargeted.fps,
                    looped: retargeted.looped,
                    actuates: Vec::new(),
                    clip: Some(retargeted),
                    lint_cfg: LintConfig::default(),
                })
            }

            "foot_lock" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("foot_lock() must follow a 3D clip stage".into());
                };
                let thresh = get_kw(&call.args, "thresh")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.05)
                    * sc;
                if let Some(ref mut c) = clip {
                    apply_foot_lock_3d(&rig, c, thresh);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "polish_motion" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("polish_motion() must follow a 3D clip stage".into());
                };
                let passes = get_pos_or_kw(&call.args, 0, "passes")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(4.0) as usize;
                if let Some(ref mut c) = clip {
                    apply_motion_polish_3d(&rig, c, passes);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "ragdoll_death" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    fps,
                    lint_cfg: lc,
                    clip: Some(src_clip),
                    ..
                } = finalized
                else {
                    return Err("ragdoll_death() must follow a 3D clip stage".into());
                };
                let trig = get_kw(&call.args, "at")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.15);
                let extra_dur = get_kw(&call.args, "duration")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.85);
                let impulse = get_kw(&call.args, "impulse")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(-2.8, 0.2, 1.4));
                let out_name = get_kw(&call.args, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .map(ToOwned::to_owned)
                    .unwrap_or_else(|| format!("{name}_ragdoll"));
                let rd = generate_ragdoll_death_3d(&rig, &src_clip, trig, extra_dur, impulse, out_name.clone());
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: out_name,
                    duration: rd.duration,
                    fps,
                    looped: false,
                    actuates: Vec::new(),
                    clip: Some(rd),
                    lint_cfg: lc,
                })
            }

            "pair_scene" => {
                let a_name = get_pos_or_kw(&call.args, 0, "a")
                    .ok_or("pair_scene() requires clip A")?
                    .as_str()?;
                let b_name = get_pos_or_kw(&call.args, 1, "b")
                    .ok_or("pair_scene() requires clip B")?
                    .as_str()?;
                let (rig_a, clip_a) = match env.get(a_name) {
                    Some(RuntimeVal::ClipBuilder { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                    _ => return Err(format!("pair_scene(): 3D clip '{a_name}' not found")),
                };
                let (rig_b, clip_b) = match env.get(b_name) {
                    Some(RuntimeVal::ClipBuilder { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                    _ => return Err(format!("pair_scene(): 3D clip '{b_name}' not found")),
                };
                let off_a = get_kw(&call.args, "offset_a")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(-0.55, 0.0, 0.0))
                    * sc;
                let off_b = get_kw(&call.args, "offset_b")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(0.65, 0.0, 0.0))
                    * sc;
                let yaw_a = get_kw(&call.args, "yaw_a")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.0);
                let yaw_b = get_kw(&call.args, "yaw_b")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(180.0);
                let sync_hb = get_kw(&call.args, "sync_hitbox")
                    .map(|v| v.as_bool())
                    .transpose()?
                    .unwrap_or(true);
                let sname = get_kw(&call.args, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("pair_scene_3d")
                    .to_string();
                let (rig, clip) = compose_pair_scene_3d(
                    &rig_a, &clip_a, off_a, yaw_a, &rig_b, &clip_b, off_b, yaw_b, sync_hb, sname.clone(),
                );
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: sname,
                    duration: clip.duration,
                    fps: clip.fps,
                    looped: false,
                    actuates: Vec::new(),
                    clip: Some(clip),
                    lint_cfg: LintConfig::default(),
                })
            }

            "blink_cycle" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("blink_cycle() must follow a 3D clip stage".into());
                };
                let interval = get_kw(&call.args, "interval")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(2.6);
                let bdur = get_kw(&call.args, "duration")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.18);
                let phase = get_kw(&call.args, "phase")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.25);
                if let Some(ref mut c) = clip {
                    apply_blink_cycle_3d(c, interval, bdur, phase);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "lip_sync" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("lip_sync() must follow a 3D clip stage".into());
                };
                let text = get_pos_or_kw(&call.args, 0, "text")
                    .ok_or("lip_sync() requires text=\"...\"")?
                    .as_str()?;
                let at = get_kw(&call.args, "at")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.05);
                let cps = get_kw(&call.args, "cps")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(12.0);
                if let Some(ref mut c) = clip {
                    apply_lip_sync_3d(c, text, at, cps);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "clean_mocap" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    mut looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("clean_mocap() must follow a 3D clip stage".into());
                };
                let mut cfg = CleanMocapConfig::default();
                if let Some(d) = get_kw(&call.args, "denoise").map(|v| v.as_f64()).transpose()? {
                    cfg.denoise_passes = (d.max(0.0) as usize).min(12);
                }
                if let Some(fl) = get_kw(&call.args, "foot_lock").map(|v| v.as_bool()).transpose()? {
                    cfg.lock_feet = fl;
                }
                if let Some(ft) = get_kw(&call.args, "foot_thresh").map(|v| v.as_f64()).transpose()? {
                    cfg.foot_thresh_m = ft.clamp(0.005, 0.20) * *units_scale;
                }
                if let Some(gz) = get_kw(&call.args, "ground_z").map(|v| v.as_f64()).transpose()? {
                    cfg.ground_z = Some(gz * *units_scale);
                }
                if let Some(lb) = get_kw(&call.args, "loop_blend").map(|v| v.as_bool()).transpose()? {
                    cfg.make_loop = lb;
                }
                if let Some(ref mut c) = clip {
                    clean_mocap_3d(&rig, c, cfg);
                    looped = c.looped;
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "stepped" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("stepped() must follow a 3D clip stage".into());
                };
                let target_fps = get_pos_or_kw(&call.args, 0, "fps")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(12.0);
                let keep_root_smooth = get_kw(&call.args, "keep_root_smooth")
                    .map(|v| v.as_bool())
                    .transpose()?
                    .unwrap_or(true);
                if let Some(ref mut c) = clip {
                    apply_stepped_3d(&rig, c, target_fps, keep_root_smooth);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "squash_stretch" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("squash_stretch() must follow a 3D clip stage".into());
                };
                let amount = get_kw(&call.args, "amount")
                    .or_else(|| get_pos_or_kw(&call.args, 0, "amount"))
                    .and_then(|v| v.as_f64().ok())
                    .unwrap_or(0.22);
                let at = get_kw(&call.args, "at").map(|v| v.as_f64()).transpose()?;
                let window = get_kw(&call.args, "window")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.22);
                let bones: Vec<String> = match get_kw(&call.args, "bones") {
                    Some(Value::List(items)) => items
                        .iter()
                        .filter_map(|v| v.as_str().ok().map(|s| s.to_string()))
                        .collect(),
                    _ => Vec::new(),
                };
                if let Some(ref mut c) = clip {
                    apply_squash_stretch_3d(&rig, c, &bones, amount, at, window);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "hitstop" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("hitstop() must follow a 3D clip stage".into());
                };
                let at = get_pos_or_kw(&call.args, 0, "at")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(duration * 0.35);
                let frames = get_kw(&call.args, "frames")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(3.0)
                    .max(1.0) as usize;
                let shake = get_kw(&call.args, "shake")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.015)
                    * *units_scale;
                if let Some(ref mut c) = clip {
                    apply_hitstop_3d(c, at, frames, shake);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "jiggle_bone" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("jiggle_bone() must follow a 3D clip stage".into());
                };
                let mut bones: Vec<String> = Vec::new();
                if let Some(b) = get_pos_or_kw(&call.args, 0, "bone") {
                    if let Ok(s) = b.as_str() {
                        bones.push(s.to_string());
                    } else if let Value::List(items) = b {
                        for it in items {
                            if let Ok(s) = it.as_str() {
                                bones.push(s.to_string());
                            }
                        }
                    }
                }
                if let Some(Value::List(items)) = get_kw(&call.args, "bones") {
                    for it in items {
                        if let Ok(s) = it.as_str() {
                            bones.push(s.to_string());
                        }
                    }
                }
                let stiffness = get_kw(&call.args, "stiffness")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(75.0);
                let damping = get_kw(&call.args, "damping")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(5.5);
                let amp = get_kw(&call.args, "amp")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.45);
                let gravity = get_kw(&call.args, "gravity")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.0);
                if let Some(ref mut c) = clip {
                    apply_jiggle_bone_3d(&rig, c, &bones, stiffness, damping, amp, gravity);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }

            "groom_curves" => {
                let RuntimeVal::Rig(mut rig) = input else {
                    return Err("groom_curves() requires a 3D rig input".into());
                };
                let name = get_pos_or_kw(&call.args, 0, "name")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("hair_groom")
                    .to_string();
                let attach_name = get_kw(&call.args, "attach")
                    .map(|v| v.as_str())
                    .transpose()?
                    .unwrap_or("head");
                let attach_id = rig
                    .link_id(attach_name)
                    .or_else(|| rig.link_id("head"))
                    .or_else(|| rig.link_id("chest"))
                    .unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let default_scalp = rig.links[attach_id.0]
                    .bone_tail_local
                    .map(|tail| attach_tf.transform_point(tail * 0.55))
                    .unwrap_or(attach_tf.pos + Vec3::new(0.0, 0.0, 0.08));
                let sc = *units_scale;
                let scalp = get_kw(&call.args, "at")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .map(|p| p * sc)
                    .unwrap_or(default_scalp);
                let scalp_r = get_kw(&call.args, "radius")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.09)
                    * sc;
                let length = get_kw(&call.args, "length")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.42)
                    * sc;
                let guides = get_kw(&call.args, "guides")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(8.0) as usize;
                let strands = get_kw(&call.args, "strands")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(48.0) as usize;
                let cvs = get_kw(&call.args, "cvs")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(6.0) as usize;
                let clump = get_kw(&call.args, "clump")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.45);
                let width_root = get_kw(&call.args, "width_root")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.008)
                    * sc;
                let width_tip = get_kw(&call.args, "width_tip")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.001)
                    * sc;
                let col_v = get_kw(&call.args, "color")
                    .map(|v| v.as_vec3())
                    .transpose()?
                    .unwrap_or(Vec3::new(0.24, 0.16, 0.10));
                rig.grooms.retain(|g| g.name != name);
                rig.grooms.push(GroomCurves3D::make_groom_3d(
                    name,
                    attach_id,
                    attach_tf,
                    scalp,
                    scalp_r,
                    length,
                    guides,
                    strands,
                    cvs,
                    clump,
                    width_root,
                    width_tip,
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    ClothMaterial::hair(),
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "shutter" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                    lint_cfg: lc,
                } = finalized
                else {
                    return Err("shutter() must follow a 3D clip stage".into());
                };
                let subframes = get_pos_or_kw(&call.args, 0, "subframes")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(3.0)
                    .clamp(1.0, 9.0) as usize;
                let open = get_kw(&call.args, "open")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(-0.25);
                let close = get_kw(&call.args, "close")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.25);
                if let Some(ref mut c) = clip {
                    c.shutter = Some((subframes, open, close));
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                    lint_cfg: lc,
                })
            }
            other => Err(format!("unknown 3D gamedev operator '{other}'")),
        }
    }
}
