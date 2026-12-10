//! 2D Cloth, Props, Combat, Traversal, Quadruped, Ragdoll, Synced Duel, Facial, Retarget & State-Machine DSL Dispatch.

use crate::engine::{get_kw, get_pos_or_kw, BoneDryEngine, RuntimeVal};
use crate::engine_2d::{
    ensure_clip_2d, expect_rig_2d, finalize_clip_builder_2d, parse_color_rgb, parse_str_list,
};
use bonedry_bind::{
    build_chest_prop_2d, build_rope_2d, build_sign_prop_2d, build_weapon_prop_2d,
};
use bonedry_core::dsl::{CallExpr, Value};
use bonedry_core::{
    AnimEvent, Clip2D, ClothGarment2D, ClothMaterial, EquippedProp2D, HitboxKind, HitboxWindow2D,
    Mesh2D, Rig2D, RootMotionMode, SlotSwap2D, Socket2D, StateMachineSpec, StateNodeSpec,
    StateTransitionSpec, Vec2,
};
use bonedry_lint::LintConfig;
use bonedry_motion::{
    apply_additive_layer_2d, apply_blink_cycle_2d, apply_foot_lock_2d, apply_hitstop_2d,
    apply_jiggle_bone_2d, apply_lip_sync_2d, apply_look_at_2d, apply_motion_polish_2d,
    apply_root_motion_2d, apply_stepped_2d, apply_two_hand_grip_2d, compose_pair_scene_2d,
    generate_crouch_walk_2d, generate_dodge_roll_2d, generate_hit_react_2d,
    generate_idle_breathe_2d, generate_jump_arc_2d, generate_quadruped_gait_2d,
    generate_ragdoll_death_2d, generate_run_cycle_2d, generate_strafe_pack_2d,
    generate_swing_attack_2d, mirror_clip_2d, retarget_clip_3d_to_2d,
};
use bonedry_solve::{simulate_cloth_2d, ClothSim2DConfig};
use std::collections::HashMap;
use std::sync::Arc;

pub(crate) fn is_gamedev_2d_op(name: &str) -> bool {
    matches!(
        name,
        "cloth_cape" | "cloth_cape_2d"
            | "cloth_skirt" | "cloth_skirt_2d" | "cloth_panel" | "cloth_panel_2d"
            | "cloth_hair" | "cloth_hair_2d"
            | "cloth_sim" | "cloth_sim_2d"
            | "rope_2d" | "prop_chest_2d" | "prop_sign" | "prop_sign_2d"
            | "ground_plane" | "socket" | "equip" | "retarget"
            | "idle_breathe" | "run_cycle" | "swing_attack" | "hit_react"
            | "mirror_clip" | "additive_layer" | "root_motion"
            | "event" | "hitbox" | "swap_slot" | "pack_clips"
            | "look_at" | "two_hand_grip" | "jump_arc" | "dodge_roll"
            | "crouch_walk" | "strafe_pack" | "quadruped_gait" | "state_machine"
            | "foot_lock" | "polish_motion" | "ragdoll_death" | "pair_scene"
            | "blink_cycle" | "lip_sync"
            | "stepped" | "hitstop" | "jiggle_bone"
    )
}

#[inline(never)]
pub(crate) fn eval_gamedev_call_2d(
    engine: &BoneDryEngine,
    call: &CallExpr,
    input: RuntimeVal,
    env: &HashMap<String, RuntimeVal>,
    units_scale: f64,
    ppu_2d: f64,
) -> Result<RuntimeVal, String> {
    let sc = units_scale;
    let _ = engine;
    match call.name.as_str() {
        "cloth_cape" | "cloth_cape_2d" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("cape")
                .to_string();
            let attach_name = get_kw(&call.args, "attach")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("torso");
            let attach_id = rig
                .link_id(attach_name)
                .or_else(|| rig.link_id("chest"))
                .unwrap_or(rig.root);
            let attach_tf = rig.links[attach_id.0].rest_world;
            let default_collar = rig.links[attach_id.0]
                .bone_length
                .map(|len| attach_tf.transform_point(Vec2::new(len * 0.85, 0.0)))
                .unwrap_or(attach_tf.pos);
            let collar = get_kw(&call.args, "at")
                .map(|v| v.as_vec2())
                .transpose()?
                .map(|p| p * sc)
                .unwrap_or(default_collar);
            let width_top = get_kw(&call.args, "width_top")
                .or_else(|| get_kw(&call.args, "width"))
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.08)
                * sc;
            let width_bottom = get_kw(&call.args, "width_bottom")
                .or_else(|| get_kw(&call.args, "flare"))
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(width_top * 3.5)
                * sc;
            let length = get_kw(&call.args, "length")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.72)
                * sc;
            let cols = get_kw(&call.args, "cols")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(4.0) as usize;
            let rows = get_kw(&call.args, "rows")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(7.0) as usize;
            let z_order = get_kw(&call.args, "z_order")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(-5.0) as i32;
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?.unwrap_or([0.76, 0.18, 0.20]);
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
            // Replace any existing garment with the same name
            rig.cloths.retain(|c| c.name != name);
            rig.cloths.push(ClothGarment2D::make_cape_2d(
                name,
                attach_id,
                attach_tf,
                collar,
                width_top,
                width_bottom,
                length,
                cols,
                rows,
                z_order,
                [col_rgb[0], col_rgb[1], col_rgb[2], 1.0],
                mat,
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_skirt" | "cloth_skirt_2d" | "cloth_panel" | "cloth_panel_2d" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let is_panel = call.name.starts_with("cloth_panel");
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or(if is_panel { "banner" } else { "skirt" })
                .to_string();
            let attach_name = get_kw(&call.args, "attach")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or(if is_panel { &rig.links[rig.root.0].name } else { "pelvis" })
                .to_string();
            let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
            let attach_tf = rig.links[attach_id.0].rest_world;
            let at = get_kw(&call.args, "at")
                .map(|v| v.as_vec2())
                .transpose()?
                .map(|p| p * sc)
                .unwrap_or(attach_tf.pos);
            let width_top = get_kw(&call.args, "width_top")
                .or_else(|| get_kw(&call.args, "width"))
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(if is_panel { 0.45 } else { 0.16 })
                * sc;
            let width_bottom = get_kw(&call.args, "width_bottom")
                .or_else(|| get_kw(&call.args, "flare"))
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(if is_panel { width_top } else { width_top * 2.1 })
                * sc;
            let length = get_kw(&call.args, "length")
                .or_else(|| get_kw(&call.args, "height"))
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(if is_panel { 0.65 } else { 0.42 })
                * sc;
            let cols = get_kw(&call.args, "cols")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(5.0) as usize;
            let rows = get_kw(&call.args, "rows")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(7.0) as usize;
            let z_order = get_kw(&call.args, "z_order")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(4.0) as i32;
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?.unwrap_or([0.28, 0.56, 0.84]);
            let mat_name = get_kw(&call.args, "material")
                .or_else(|| get_kw(&call.args, "preset"))
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("cotton");
            let mat = ClothMaterial::from_preset(mat_name);
            rig.cloths.retain(|c| c.name != name);
            rig.cloths.push(ClothGarment2D::make_skirt_2d(
                name,
                attach_id,
                attach_tf,
                at,
                width_top,
                width_bottom,
                length,
                cols,
                rows,
                z_order,
                [col_rgb[0], col_rgb[1], col_rgb[2], 1.0],
                mat,
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_hair" | "cloth_hair_2d" => {
            let mut rig = expect_rig_2d(input, "cloth_hair()")?;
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
            let at = get_kw(&call.args, "at")
                .map(|v| v.as_vec2())
                .transpose()?
                .map(|p| p * sc)
                .unwrap_or(attach_tf.pos + Vec2::new(-0.08 * sc, 0.12 * sc));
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
                .unwrap_or(3.0) as usize;
            let rows = get_kw(&call.args, "rows")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(6.0) as usize;
            let z_order = get_kw(&call.args, "z_order")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0) as i32;
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?.unwrap_or([0.28, 0.18, 0.10]);
            rig.cloths.retain(|c| c.name != name);
            rig.cloths.push(ClothGarment2D::make_hair_2d(
                name,
                attach_id,
                attach_tf,
                at,
                width,
                length,
                cols,
                rows,
                z_order,
                [col_rgb[0], col_rgb[1], col_rgb[2], 1.0],
                ClothMaterial::hair(),
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_sim" | "cloth_sim_2d" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("cloth_sim() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let mut cfg = ClothSim2DConfig {
                gravity: rig.gravity,
                ..ClothSim2DConfig::default()
            };
            if let Some(g) = get_kw(&call.args, "gravity").map(|v| v.as_vec2()).transpose()? {
                cfg.gravity = g;
            }
            if let Some(w) = get_kw(&call.args, "wind").map(|v| v.as_vec2()).transpose()? {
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
                simulate_cloth_2d(&rig, c, &cfg);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "rope_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("rope_2d");
            let from = get_kw(&call.args, "from")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::new(-1.0, 1.2))
                * sc;
            let to = get_kw(&call.args, "to")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::new(1.0, 1.2))
                * sc;
            let segments = get_kw(&call.args, "segments")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(8.0) as usize;
            let radius = get_kw(&call.args, "radius")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.038)
                * sc;
            let pin_end = get_kw(&call.args, "pin_end")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(false);
            let mut rig = build_rope_2d(name, from, to, segments, radius, pin_end)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "prop_chest_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("chest_2d");
            let mut rig = build_chest_prop_2d(name)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "prop_sign" | "prop_sign_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("sign_2d");
            let mut rig = build_sign_prop_2d(name)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "ground_plane" => {
            let mut rig = expect_rig_2d(input, "ground_plane()")?;
            let y = get_kw(&call.args, "y")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                * sc;
            rig.ground_y = Some(y);
            if let Some(f) = get_kw(&call.args, "friction").map(|v| v.as_f64()).transpose()? {
                for l in &mut rig.links {
                    l.friction = f;
                }
            }
            if let Some(r) = get_kw(&call.args, "restitution").map(|v| v.as_f64()).transpose()? {
                for l in &mut rig.links {
                    l.restitution = r;
                }
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        "socket" => {
            let mut rig = expect_rig_2d(input, "socket()")?;
            let sname = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("socket() requires name")?
                .as_str()?
                .to_string();
            let parent_name = get_kw(&call.args, "parent")
                .or_else(|| get_kw(&call.args, "bone"))
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or(&rig.links[rig.root.0].name)
                .to_string();
            let parent = rig
                .link_id(&parent_name)
                .ok_or_else(|| format!("socket '{sname}': unknown parent '{parent_name}'"))?;
            let local_offset = get_kw(&call.args, "at")
                .or_else(|| get_kw(&call.args, "offset"))
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let local_angle = get_kw(&call.args, "angle")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                .to_radians();
            let scale = get_kw(&call.args, "scale")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ONE);
            rig.sockets.retain(|s| s.name != sname);
            rig.sockets.push(Socket2D {
                name: sname,
                parent,
                local_offset,
                local_angle,
                scale,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "equip" => {
            let mut rig = expect_rig_2d(input, "equip()")?;
            let preset = get_pos_or_kw(&call.args, 0, "preset")
                .ok_or("equip() requires preset (sword, greatsword, axe, staff, shield, rifle)")?
                .as_str()?;
            let sock_name = get_kw(&call.args, "socket")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("weapon_R")
                .to_string();
            let prop_name = get_kw(&call.args, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or(preset)
                .to_string();
            let scale = get_kw(&call.args, "scale")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?;
            let extra_off = get_kw(&call.args, "offset")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let extra_ang = get_kw(&call.args, "angle")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                .to_radians();
            let z_order = get_kw(&call.args, "z_order")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(6.0) as i32;

            let (parent, base_off, base_ang) = if let Some(s) =
                rig.sockets.iter().find(|s| s.name == sock_name)
            {
                (s.parent, s.local_offset, s.local_angle)
            } else {
                let parent_id = rig
                    .link_id("forearm_R")
                    .or_else(|| rig.link_id("hand_R"))
                    .unwrap_or(rig.root);
                let len = rig.links[parent_id.0].bone_length.unwrap_or(0.24);
                let off = Vec2::new(len, 0.0);
                rig.sockets.push(Socket2D {
                    name: sock_name.clone(),
                    parent: parent_id,
                    local_offset: off,
                    local_angle: 0.0,
                    scale: Vec2::ONE,
                });
                (parent_id, off, 0.0)
            };

            // Support mounting any custom loaded .svg or assembly_2d part onto a socket, else procedural preset
            let custom_mesh: Option<Arc<Mesh2D>> = env
                .values()
                .find_map(|v| match v {
                    RuntimeVal::Assembly2D(parts) => parts
                        .iter()
                        .find(|p| p.name == preset)
                        .and_then(|p| p.mesh.clone()),
                    _ => None,
                })
                .or_else(|| engine.store.current.parts_2d.get(preset).cloned());

            let (mesh, base_local, tip_local, offhand_grip_local) = if let Some(cm) = custom_mesh {
                let mut m = (*cm).clone();
                if (scale - 1.0).abs() > 1e-4 {
                    for p in &mut m.positions {
                        *p = *p * scale;
                    }
                    for o in &mut m.outline {
                        *o = *o * scale;
                    }
                }
                if let Some(c) = col_rgb {
                    m.style.fill = [c[0], c[1], c[2], 1.0];
                }
                let bb = m.aabb();
                let sz = bb.size();
                let (b, t) = if sz.x >= sz.y {
                    (Vec2::new(bb.min.x, 0.0), Vec2::new(bb.max.x, 0.0))
                } else {
                    (Vec2::new(0.0, bb.min.y), Vec2::new(0.0, bb.max.y))
                };
                (Arc::new(m), b, t, None)
            } else {
                build_weapon_prop_2d(preset, &prop_name, scale, col_rgb)?
            };
            rig.equipped_props.retain(|p| p.name != prop_name);
            rig.equipped_props.push(EquippedProp2D {
                name: prop_name,
                socket_name: sock_name,
                parent,
                local_offset: base_off + extra_off,
                local_angle: base_ang + extra_ang,
                mesh,
                base_local,
                tip_local,
                offhand_grip_local,
                z_order,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "retarget" => {
            let dst_rig = expect_rig_2d(input, "retarget()")?;
            let src_name = get_pos_or_kw(&call.args, 0, "clip")
                .ok_or("retarget() requires 3D source clip variable name")?
                .as_str()?;
            let (src_rig, src_clip) = match env.get(src_name) {
                Some(RuntimeVal::ClipBuilder { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                _ => return Err(format!("retarget(): 3D source clip '{src_name}' not found")),
            };
            let out_name = get_kw(&call.args, "name")
                .map(|v| v.as_str())
                .transpose()?
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("{}_2d", src_clip.name));
            let c2d = retarget_clip_3d_to_2d(&src_rig, &src_clip, &dst_rig, out_name.clone());
            Ok(RuntimeVal::ClipBuilder2D {
                rig: dst_rig,
                name: out_name,
                duration: c2d.duration,
                fps: c2d.fps,
                looped: c2d.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c2d),
                lint_cfg: LintConfig::default(),
            })
        }

        "idle_breathe" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("idle_breathe() requires a 2D animate() pipeline".into());
            };
            let amp = get_kw(&call.args, "amp")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            let c = generate_idle_breathe_2d(&rig, name.clone(), duration, fps, amp);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "run_cycle" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("run_cycle() requires a 2D animate() pipeline".into());
            };
            let speed = get_kw(&call.args, "speed")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(3.4);
            let stride = get_kw(&call.args, "stride")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.25)
                * sc;
            let c = generate_run_cycle_2d(&rig, name.clone(), duration, fps, speed, stride);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "swing_attack" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("swing_attack() requires a 2D animate() pipeline".into());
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
                .unwrap_or(0.24)
                * sc;
            let c = generate_swing_attack_2d(&rig, name.clone(), duration, fps, arm, damage, radius);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "hit_react" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("hit_react() requires a 2D animate() pipeline".into());
            };
            let dir_x = match get_kw(&call.args, "dir") {
                Some(Value::Tuple(v)) if !v.is_empty() => v[0].as_f64()?,
                Some(v) => v.as_f64()?,
                None => -1.0,
            };
            let strength = get_kw(&call.args, "strength")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            let c = generate_hit_react_2d(&rig, name.clone(), duration, fps, dir_x, strength);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "mirror_clip" => {
            let finalized = finalize_clip_builder_2d(input);
            let (rig, src_clip, lc) = match finalized {
                RuntimeVal::ClipBuilder2D {
                    rig,
                    clip: Some(c),
                    lint_cfg: lc,
                    ..
                } => (rig, c, lc),
                _ => {
                    let cname = get_pos_or_kw(&call.args, 0, "clip")
                        .ok_or("mirror_clip() requires a 2D clip input or variable name")?
                        .as_str()?;
                    match env.get(cname) {
                        Some(RuntimeVal::ClipBuilder2D {
                            rig,
                            clip: Some(c),
                            lint_cfg: lc,
                            ..
                        }) => (rig.clone(), c.clone(), lc.clone()),
                        _ => return Err(format!("mirror_clip(): 2D clip '{cname}' not found")),
                    }
                }
            };
            let out_name = get_kw(&call.args, "name")
                .map(|v| v.as_str())
                .transpose()?
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("{}_mirrored", src_clip.name));
            let mirrored = mirror_clip_2d(&rig, &src_clip, out_name.clone());
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: out_name,
                duration: mirrored.duration,
                fps: mirrored.fps,
                looped: mirrored.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(mirrored),
                lint_cfg: lc,
            })
        }

        "additive_layer" => {
            let finalized = finalize_clip_builder_2d(input);
            let (rig, base_clip, overlay_clip, lc) = match finalized {
                RuntimeVal::ClipBuilder2D {
                    rig,
                    clip: Some(base_c),
                    lint_cfg: lc,
                    ..
                } => {
                    let ov_name = get_pos_or_kw(&call.args, 0, "overlay")
                        .ok_or("additive_layer() requires overlay clip name")?
                        .as_str()?;
                    let ov_c = match env.get(ov_name) {
                        Some(RuntimeVal::ClipBuilder2D { clip: Some(c), .. }) => c.clone(),
                        _ => return Err(format!("additive_layer(): 2D clip '{ov_name}' not found")),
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
                        Some(RuntimeVal::ClipBuilder2D {
                            rig,
                            clip: Some(c),
                            lint_cfg: lc,
                            ..
                        }) => (rig.clone(), c.clone(), lc.clone()),
                        _ => return Err(format!("additive_layer(): 2D clip '{base_name}' not found")),
                    };
                    let ov_c = match env.get(ov_name) {
                        Some(RuntimeVal::ClipBuilder2D { clip: Some(c), .. }) => c.clone(),
                        _ => return Err(format!("additive_layer(): 2D clip '{ov_name}' not found")),
                    };
                    (rig, base_c, ov_c, lc)
                }
            };
            let mask_names = parse_str_list(get_kw(&call.args, "mask"))?;
            let mut mask_ids = Vec::with_capacity(mask_names.len());
            for bn in &mask_names {
                if let Some(lid) = rig.link_id(bn) {
                    mask_ids.push(lid);
                } else {
                    return Err(format!("additive_layer(): unknown 2D bone '{bn}'"));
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
            let layered = apply_additive_layer_2d(
                &rig,
                &base_clip,
                &overlay_clip,
                &mask_ids,
                weight,
                out_name.clone(),
            );
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: out_name,
                duration: layered.duration,
                fps: layered.fps,
                looped: layered.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(layered),
                lint_cfg: lc,
            })
        }

        "root_motion" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("root_motion() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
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
                apply_root_motion_2d(&rig, c, mode);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "event" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("event() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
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
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "hitbox" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("hitbox() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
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
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let radius = get_kw(&call.args, "radius")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.22)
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
                c.hitboxes.push(HitboxWindow2D {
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
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "swap_slot" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("swap_slot() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let time = get_kw(&call.args, "at")
                .or_else(|| get_kw(&call.args, "time"))
                .ok_or("swap_slot() requires at=<seconds>")?
                .as_f64()?;
            let slot = get_pos_or_kw(&call.args, 0, "slot")
                .ok_or("swap_slot() requires slot name")?
                .as_str()?
                .to_string();
            let attachment = get_kw(&call.args, "attachment")
                .or_else(|| get_kw(&call.args, "to"))
                .map(|v| v.as_str().map(ToOwned::to_owned))
                .transpose()?
                .unwrap_or_default();
            if let Some(ref mut c) = clip {
                c.slot_swaps.push(SlotSwap2D {
                    time,
                    slot,
                    attachment,
                });
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "pack_clips" => {
            let finalized = finalize_clip_builder_2d(input);
            let list_val = get_pos_or_kw(&call.args, 0, "clips")
                .ok_or("pack_clips() requires a list of clips, e.g. pack_clips([idle, walk, run])")?
                .as_list()?;
            let mut gathered: Vec<(Rig2D, Clip2D, LintConfig)> = Vec::new();
            if let RuntimeVal::ClipBuilder2D {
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
                    Some(RuntimeVal::ClipBuilder2D {
                        rig,
                        clip: Some(c),
                        lint_cfg: lc,
                        ..
                    }) => gathered.push((rig.clone(), c.clone(), lc.clone())),
                    _ => return Err(format!("pack_clips(): 2D clip '{cname}' not found")),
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
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: pname,
                duration: pdur,
                fps: pfps,
                looped: ploop,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(primary),
                lint_cfg: lc,
            })
        }

        "look_at" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("look_at() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let target = get_pos_or_kw(&call.args, 0, "target")
                .ok_or("look_at() requires target=(x,y)")?
                .as_vec2()?
                * sc;
            let weight = get_kw(&call.args, "weight")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            if let Some(ref mut c) = clip {
                apply_look_at_2d(&rig, c, target, weight);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "two_hand_grip" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("two_hand_grip() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let prop = get_pos_or_kw(&call.args, 0, "prop")
                .map(|v| v.as_str())
                .transpose()?;
            let arm = get_kw(&call.args, "arm")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("left");
            if let Some(ref mut c) = clip {
                apply_two_hand_grip_2d(&rig, c, prop, arm);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "jump_arc" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("jump_arc() requires a 2D animate() pipeline".into());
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
            let c = generate_jump_arc_2d(&rig, name.clone(), duration, fps, height, forward);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "dodge_roll" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("dodge_roll() requires a 2D animate() pipeline".into());
            };
            let dir_x = match get_kw(&call.args, "dir") {
                Some(Value::Tuple(v)) if !v.is_empty() => v[0].as_f64()?,
                Some(v) => v.as_f64()?,
                None => 1.0,
            };
            let dist = get_kw(&call.args, "distance")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.35)
                * sc;
            let c = generate_dodge_roll_2d(&rig, name.clone(), duration, fps, dir_x, dist);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "crouch_walk" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("crouch_walk() requires a 2D animate() pipeline".into());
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
            let c = generate_crouch_walk_2d(&rig, name.clone(), duration, fps, speed, stride);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "strafe_pack" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("strafe_pack() requires a 2D animate() pipeline".into());
            };
            let speed = get_kw(&call.args, "speed")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.4);
            let stride = get_kw(&call.args, "stride")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.75)
                * sc;
            let c = generate_strafe_pack_2d(&rig, name.clone(), duration, fps, speed, stride);
            let pname = c.name.clone();
            let pdur = c.duration;
            let ploop = c.looped;
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: pname,
                duration: pdur,
                fps,
                looped: ploop,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "quadruped_gait" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("quadruped_gait() requires a 2D animate() pipeline".into());
            };
            let gait = get_pos_or_kw(&call.args, 0, "gait")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("gallop");
            let speed = get_kw(&call.args, "speed")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(3.8);
            let c = generate_quadruped_gait_2d(&rig, name.clone(), duration, fps, gait, speed);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(c),
                lint_cfg: lc,
            })
        }

        "state_machine" => {
            let finalized = finalize_clip_builder_2d(input);
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = finalized
            else {
                return Err("state_machine() requires a 2D clip/pack pipeline".into());
            };
            let sm_name = get_kw(&call.args, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("LocomotionSM2D")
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
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "foot_lock" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("foot_lock() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let thresh = get_kw(&call.args, "thresh")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.05)
                * sc;
            if let Some(ref mut c) = clip {
                apply_foot_lock_2d(&rig, c, thresh);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "polish_motion" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("polish_motion() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let passes = get_pos_or_kw(&call.args, 0, "passes")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(4.0) as usize;
            if let Some(ref mut c) = clip {
                apply_motion_polish_2d(&rig, c, passes);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "ragdoll_death" => {
            let finalized = finalize_clip_builder_2d(input);
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                fps,
                lint_cfg: lc,
                clip: Some(src_clip),
                ..
            } = finalized
            else {
                return Err("ragdoll_death() requires a 2D clip pipeline".into());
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
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::new(-2.8, 1.5));
            let out_name = get_kw(&call.args, "name")
                .map(|v| v.as_str())
                .transpose()?
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("{name}_ragdoll"));
            let rd = generate_ragdoll_death_2d(&rig, &src_clip, trig, extra_dur, impulse, out_name.clone());
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: out_name,
                duration: rd.duration,
                fps,
                looped: false,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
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
                Some(RuntimeVal::ClipBuilder2D { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                _ => return Err(format!("pair_scene(): 2D clip '{a_name}' not found")),
            };
            let (rig_b, clip_b) = match env.get(b_name) {
                Some(RuntimeVal::ClipBuilder2D { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                _ => return Err(format!("pair_scene(): 2D clip '{b_name}' not found")),
            };
            let off_a = get_kw(&call.args, "offset_a")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::new(-0.55, 0.0))
                * sc;
            let off_b = get_kw(&call.args, "offset_b")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::new(0.65, 0.0))
                * sc;
            let flip_a = get_kw(&call.args, "flip_a")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(false);
            let flip_b = get_kw(&call.args, "flip_b")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(true);
            let sync_hb = get_kw(&call.args, "sync_hitbox")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(true);
            let sname = get_kw(&call.args, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("pair_scene_2d")
                .to_string();
            let (rig, clip) = compose_pair_scene_2d(
                &rig_a, &clip_a, off_a, flip_a, &rig_b, &clip_b, off_b, flip_b, sync_hb, sname.clone(),
            );
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: sname,
                duration: clip.duration,
                fps: clip.fps,
                looped: false,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(clip),
                lint_cfg: LintConfig::default(),
            })
        }

        "blink_cycle" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("blink_cycle() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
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
                apply_blink_cycle_2d(c, interval, bdur, phase);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "lip_sync" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("lip_sync() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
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
                apply_lip_sync_2d(c, text, at, cps);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "stepped" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("stepped() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let target_fps = get_pos_or_kw(&call.args, 0, "fps")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(12.0);
            let keep_root_smooth = get_kw(&call.args, "keep_root_smooth")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(true);
            if let Some(ref mut c) = clip {
                apply_stepped_2d(&rig, c, target_fps, keep_root_smooth);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "hitstop" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("hitstop() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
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
                * sc;
            if let Some(ref mut c) = clip {
                apply_hitstop_2d(c, at, frames, shake);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }

        "jiggle_bone" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("jiggle_bone() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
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
                apply_jiggle_bone_2d(&rig, c, &bones, stiffness, damping, amp, gravity);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            })
        }
        other => Err(format!("unknown 2D gamedev operator '{other}'")),
    }
}
