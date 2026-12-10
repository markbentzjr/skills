//! 2D BoneDry-Pipe DSL evaluator (`engine_2d`), cleanly decoupled from 3D `engine.rs` while
//! sharing `RuntimeVal`, `TxStore`, `AddonRegistry`, and polymorphic operator dispatch.

use crate::engine::{get_kw, get_pos_or_kw, BoneDryEngine, RuntimeVal};
use bonedry_bind::{
    bind_rigid_2d, bind_skin_2d, build_biped_2d, build_car_2d, build_plant_2d, build_quadruped_2d,
    build_ragdoll_2d, recompute_rig2d_inertia, PartInput2D, Skin2DConfig, Skin2DMethod,
};
use bonedry_core::d2::{parse_svg_str, SvgImportOptions};
use bonedry_core::dsl::{CallExpr, Value};
use bonedry_core::{
    Clip2D, DeformMode2D, DrawOrderEvent2D, EqualityConstraint2D, ExportArtifact, ExportContext2D,
    IkConstraint2D, IkSolver2DKind, JointKind2D, LinkId, Mesh2D, PathConstraint2D, PathSpacing2D,
    Rig2D, Shape2D, Transform2D, TransformConstraint2D, Vec2,
};
use bonedry_export::{extrude_clip_2d_to_3d, extrude_rig_2d_to_3d, project_rig_3d_to_2d};
use bonedry_lint::{lint_rig_and_clip_2d, LintConfig};
use bonedry_motion::{
    apply_keyframes_2d, apply_secondary_chain_2d, apply_squash_stretch_2d, blend_rig2d_policy,
    generate_actuate_2d, generate_ik_track_multi_2d, generate_jump_cycle_2d, generate_simulate_2d,
    generate_walk_cycle_2d, generate_wind_sway_2d, rollout_rig2d_policy, smooth_clip_spring_2d,
    transition_inertial_quintic_2d, ActuateTarget2D, EaseMode, IkTrack2DSpec, Keyframe2DSpec,
    PolicyMlp, WalkCycle2DConfig,
};
use bonedry_solve::{
    resolve_clip_collisions_2d, simulate_cloth_2d, ClothSim2DConfig, CollisionResolveConfig2D,
    JointDrive2D, XpbdConfig2D,
};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

fn parse_vec2_list(v: Option<&Value>, scale: f64) -> Result<Vec<Vec2>, String> {
    let Some(val) = v else {
        return Ok(Vec::new());
    };
    let items = val.as_list()?;
    let mut out = Vec::with_capacity(items.len());
    for item in items {
        out.push(item.as_vec2()? * scale);
    }
    Ok(out)
}

pub(crate) fn parse_str_list(v: Option<&Value>) -> Result<Vec<String>, String> {
    let Some(val) = v else {
        return Ok(Vec::new());
    };
    let items = val.as_list()?;
    let mut out = Vec::with_capacity(items.len());
    for item in items {
        out.push(item.as_str()?.to_string());
    }
    Ok(out)
}

pub(crate) fn parse_color_rgb(v: Option<&Value>) -> Result<Option<[f32; 3]>, String> {
    let Some(val) = v else {
        return Ok(None);
    };
    let c = val.as_vec3()?;
    Ok(Some([c.x as f32, c.y as f32, c.z as f32]))
}

fn parse_deform_mode_2d(v: Option<&Value>) -> Result<DeformMode2D, String> {
    match v.map(|x| x.as_str()).transpose()? {
        None | Some("cor") => Ok(DeformMode2D::Cor),
        Some("dqs") | Some("dual_complex") => Ok(DeformMode2D::DualComplex),
        Some("lbs") => Ok(DeformMode2D::Lbs),
        Some(other) => Err(format!("invalid 2D deform mode '{other}' (expected cor, dqs, or lbs)")),
    }
}

fn parse_ik_solver_2d(v: Option<&Value>) -> Result<IkSolver2DKind, String> {
    match v.map(|x| x.as_str()).transpose()? {
        None | Some("2bone") | Some("two_bone") => Ok(IkSolver2DKind::TwoBone),
        Some("fabrik") => Ok(IkSolver2DKind::Fabrik),
        Some("sdls") => Ok(IkSolver2DKind::Sdls),
        Some(other) => Err(format!("invalid 2D IK solver '{other}' (expected 2bone, fabrik, or sdls)")),
    }
}

/// Returns `true` if `call` should route to the 2D DSL evaluator.
pub(crate) fn is_2d_call(
    call: &CallExpr,
    input: &RuntimeVal,
    env: &HashMap<String, RuntimeVal>,
) -> bool {
    if matches!(
        input,
        RuntimeVal::Assembly2D(_) | RuntimeVal::Rig2D(_) | RuntimeVal::ClipBuilder2D { .. }
    ) {
        return true;
    }
    if matches!(
        call.name.as_str(),
        "pack_clips" | "mirror_clip" | "additive_layer" | "transition" | "pair_scene"
    ) {
        // Inspect first referenced clip variable in `env` to disambiguate 2D vs 3D standalone calls.
        let first_ref = get_pos_or_kw(&call.args, 0, "clips")
            .or_else(|| get_pos_or_kw(&call.args, 0, "base"))
            .or_else(|| get_pos_or_kw(&call.args, 0, "clip"))
            .or_else(|| get_pos_or_kw(&call.args, 0, "a"))
            .or_else(|| get_pos_or_kw(&call.args, 0, "from"));
        if let Some(val) = first_ref {
            let name_opt = match val {
                Value::List(items) => items.first().and_then(|v| v.as_str().ok()),
                _ => val.as_str().ok(),
            };
            if let Some(cname) = name_opt {
                if matches!(env.get(cname), Some(RuntimeVal::ClipBuilder2D { .. })) {
                    return true;
                }
            }
        }
    }
    matches!(
        call.name.as_str(),
        "assembly_2d"
            | "load_svg"
            | "skeleton_2d"
            | "biped_2d"
            | "quadruped_2d"
            | "ragdoll_2d"
            | "car_2d"
            | "plant_2d"
            | "rope_2d"
            | "prop_chest_2d"
            | "prop_sign"
            | "prop_sign_2d"
            | "part_rect"
            | "part_rounded_rect"
            | "part_circle"
            | "part_capsule_2d"
            | "part_gear_2d"
            | "part_poly"
            | "part_edge"
            | "rig_2d"
            | "project_2d"
            | "transition_2d"
    )
}

pub(crate) fn finalize_clip_builder_2d(val: RuntimeVal) -> RuntimeVal {
    match val {
        RuntimeVal::ClipBuilder2D {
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
            lint_cfg,
        } => {
            let mut final_clip = if let Some(c) = clip {
                Some(c)
            } else if !ik_tracks.is_empty() {
                Some(generate_ik_track_multi_2d(
                    &rig,
                    name.clone(),
                    duration,
                    fps,
                    looped,
                    &ik_tracks,
                ))
            } else if !actuates.is_empty() {
                Some(generate_actuate_2d(
                    &rig,
                    name.clone(),
                    duration,
                    fps,
                    looped,
                    &actuates,
                    XpbdConfig2D::default(),
                ))
            } else if !keyframes.is_empty() || !draw_orders.is_empty() {
                let mut c = Clip2D::new(name.clone(), duration, fps, looped);
                apply_keyframes_2d(&rig, &mut c, &keyframes, &draw_orders);
                Some(c)
            } else {
                None
            };
            if let Some(ref mut c) = final_clip {
                if (!keyframes.is_empty() || !draw_orders.is_empty())
                    && (!actuates.is_empty() || !ik_tracks.is_empty())
                {
                    apply_keyframes_2d(&rig, c, &keyframes, &draw_orders);
                }
                if !rig.cloths.is_empty() && c.cloth_tracks.is_empty() {
                    simulate_cloth_2d(&rig, c, &ClothSim2DConfig::default());
                }
            }
            RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip: final_clip,
                lint_cfg,
            }
        }
        other => other,
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn ensure_clip_2d(
    rig: &Rig2D,
    name: &str,
    duration: f64,
    fps: f64,
    looped: bool,
    actuates: &[ActuateTarget2D],
    ik_tracks: &[IkTrack2DSpec],
    keyframes: &[Keyframe2DSpec],
    draw_orders: &[DrawOrderEvent2D],
    clip: &mut Option<Clip2D>,
) {
    if clip.is_none() {
        if !ik_tracks.is_empty() {
            *clip = Some(generate_ik_track_multi_2d(
                rig, name, duration, fps, looped, ik_tracks,
            ));
        } else if !actuates.is_empty() {
            *clip = Some(generate_actuate_2d(
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                XpbdConfig2D::default(),
            ));
        } else {
            let mut c = Clip2D::new(name, duration, fps, looped);
            apply_keyframes_2d(rig, &mut c, keyframes, draw_orders);
            *clip = Some(c);
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn eval_call_2d(
    engine: &BoneDryEngine,
    call: &CallExpr,
    input: RuntimeVal,
    env: &HashMap<String, RuntimeVal>,
    units_scale: f64,
    ppu_2d: f64,
    lint_cfg: &mut LintConfig,
    pending_artifacts: &mut Vec<ExportArtifact>,
    base_dir: Option<&Path>,
) -> Result<RuntimeVal, String> {
    let sc = units_scale;
    match call.name.as_str() {
        "assembly_2d" => Ok(RuntimeVal::Assembly2D(Vec::new())),

        "load_svg" => {
            let raw_path = get_pos_or_kw(&call.args, 0, "path")
                .ok_or("load_svg() expects a path or inline SVG string")?
                .as_str()?;
            let ppu = get_kw(&call.args, "ppu")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(ppu_2d);
            let refine = get_kw(&call.args, "refine")
                .map(|v| v.as_f64())
                .transpose()?
                .map(|e| e * sc);
            let svg_text = if raw_path.trim_start().starts_with("<svg") {
                raw_path.to_string()
            } else {
                let bytes = engine.read_input_bytes_pub(raw_path, base_dir)?;
                String::from_utf8(bytes)
                    .map_err(|e| format!("SVG '{raw_path}' is not valid UTF-8: {e}"))?
            };
            let svg_parts = parse_svg_str(
                &svg_text,
                &SvgImportOptions {
                    ppu,
                    curve_steps: 10,
                    refine_edge: refine,
                },
            )?;
            let mut parts = match input {
                RuntimeVal::Assembly2D(p) => p,
                _ => Vec::new(),
            };
            for sp in svg_parts {
                parts.push(PartInput2D {
                    name: sp.name,
                    mesh: Some(Arc::new(sp.mesh)),
                    colliders: Vec::new(),
                    rest_world: Transform2D::from_pos(sp.center_world),
                    z_order: sp.z_order,
                    is_static: false,
                    restitution: 0.2,
                    friction: 0.5,
                    density: None,
                    tags: Vec::new(),
                });
            }
            Ok(RuntimeVal::Assembly2D(parts))
        }

        "part_rect" | "part_rounded_rect" | "part_circle" | "part_capsule" | "part_capsule_2d"
        | "part_gear_2d" | "part_gear" | "part_poly" | "part_edge" => {
            let mut parts = match input {
                RuntimeVal::Assembly2D(p) => p,
                RuntimeVal::Unit => Vec::new(),
                _ => return Err(format!("{} expects a 2D assembly input", call.name)),
            };
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or_else(|| format!("{} expects part name", call.name))?
                .as_str()?
                .to_string();
            let at = get_kw(&call.args, "at")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let angle_deg = get_kw(&call.args, "angle")
                .or_else(|| get_kw(&call.args, "rot"))
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0);
            let z_order = get_kw(&call.args, "z_order")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(parts.len() as f64)
                .round() as i32;
            let is_static = get_kw(&call.args, "static")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(false);
            let restitution = get_kw(&call.args, "restitution")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.2);
            let friction = get_kw(&call.args, "friction")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.5);
            let density = get_kw(&call.args, "density")
                .map(|v| v.as_f64())
                .transpose()?;
            let color = parse_color_rgb(get_kw(&call.args, "color"))?;
            let tag_opt = get_kw(&call.args, "tag").map(|v| v.as_str()).transpose()?;
            let tags = tag_opt.map(|t| vec![t.to_string()]).unwrap_or_default();

            let (mesh_opt, colliders, static_force) = match call.name.as_str() {
                "part_rect" => {
                    let sz = get_kw(&call.args, "size")
                        .ok_or("part_rect requires size=(w,h)")?
                        .as_vec2()?
                        * sc;
                    let mut m = Mesh2D::make_rect(&name, sz.x, sz.y);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let col = Shape2D::Rect { center: Vec2::ZERO, half_extents: sz * 0.5 };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_rounded_rect" => {
                    let sz = get_kw(&call.args, "size")
                        .ok_or("part_rounded_rect requires size=(w,h)")?
                        .as_vec2()?
                        * sc;
                    let r = get_kw(&call.args, "r")
                        .or_else(|| get_kw(&call.args, "radius"))
                        .map(|v| v.as_f64())
                        .transpose()?
                        .unwrap_or(0.02)
                        * sc;
                    let mut m = Mesh2D::make_rounded_rect(&name, sz.x, sz.y, r, 4);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let col = Shape2D::Rect { center: Vec2::ZERO, half_extents: sz * 0.5 };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_circle" => {
                    let r = get_kw(&call.args, "r")
                        .or_else(|| get_kw(&call.args, "radius"))
                        .ok_or("part_circle requires r=R")?
                        .as_f64()?
                        * sc;
                    let segs = get_kw(&call.args, "segs")
                        .map(|v| v.as_f64())
                        .transpose()?
                        .unwrap_or(28.0) as usize;
                    let mut m = Mesh2D::make_circle(&name, r, segs);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let col = Shape2D::Circle { center: Vec2::ZERO, radius: r };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_capsule" | "part_capsule_2d" => {
                    let r = get_kw(&call.args, "r")
                        .ok_or("part_capsule requires r=R")?
                        .as_f64()?
                        * sc;
                    let len = get_kw(&call.args, "len")
                        .ok_or("part_capsule requires len=L")?
                        .as_f64()?
                        * sc;
                    let vert = get_kw(&call.args, "vertical")
                        .map(|v| v.as_bool())
                        .transpose()?
                        .unwrap_or(false);
                    let mut m = Mesh2D::make_capsule(&name, r, len, vert, 12);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let hl = 0.5 * len;
                    let col = if vert {
                        Shape2D::Capsule { a: Vec2::new(0.0, -hl), b: Vec2::new(0.0, hl), radius: r }
                    } else {
                        Shape2D::Capsule { a: Vec2::new(-hl, 0.0), b: Vec2::new(hl, 0.0), radius: r }
                    };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_gear_2d" | "part_gear" => {
                    let teeth = get_kw(&call.args, "teeth")
                        .map(|v| v.as_f64())
                        .transpose()?
                        .unwrap_or(16.0) as usize;
                    let module = get_kw(&call.args, "module")
                        .map(|v| v.as_f64())
                        .transpose()?
                        .unwrap_or(0.01)
                        * sc;
                    let mut m = Mesh2D::make_gear(&name, teeth, module);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let pitch_r = 0.5 * (teeth as f64) * module;
                    let col = Shape2D::Circle { center: Vec2::ZERO, radius: pitch_r };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_poly" => {
                    let pts = parse_vec2_list(get_kw(&call.args, "pts"), sc)?;
                    if pts.len() < 3 {
                        return Err("part_poly requires pts=[(x,y), ...] with >= 3 points".into());
                    }
                    let refine = get_kw(&call.args, "refine")
                        .map(|v| v.as_f64())
                        .transpose()?
                        .map(|e| e * sc);
                    let mut m = if let Some(edge) = refine {
                        Mesh2D::make_polygon_refined(&name, &pts, edge)
                    } else {
                        Mesh2D::make_polygon(&name, &pts)
                    };
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    (Some(Arc::new(m)), Vec::new(), false)
                }
                "part_edge" => {
                    let pts = parse_vec2_list(get_kw(&call.args, "pts"), sc)?;
                    if pts.len() < 2 {
                        return Err("part_edge requires pts=[(x,y), ...] with >= 2 points".into());
                    }
                    let closed = get_kw(&call.args, "closed")
                        .map(|v| v.as_bool())
                        .transpose()?
                        .unwrap_or(false);
                    (None, vec![Shape2D::EdgeChain { points: pts, closed }], true)
                }
                _ => unreachable!(),
            };

            parts.push(PartInput2D {
                name,
                mesh: mesh_opt,
                colliders,
                rest_world: Transform2D::from_pos_angle(at, angle_deg.to_radians()),
                z_order,
                is_static: is_static || static_force,
                restitution,
                friction,
                density,
                tags,
            });
            Ok(RuntimeVal::Assembly2D(parts))
        }

        "rig_2d" | "rig_from_parts" => {
            let parts = match input {
                RuntimeVal::Assembly2D(p) => p,
                _ => return Err("rig_2d expects a 2D assembly input".into()),
            };
            let root = get_kw(&call.args, "root").map(|v| v.as_str()).transpose()?;
            let name = get_kw(&call.args, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("rig_2d");
            let density = get_kw(&call.args, "density")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(100.0);
            let gravity = get_kw(&call.args, "gravity")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::new(0.0, -9.81));
            let ground_y = get_kw(&call.args, "ground_y")
                .map(|v| v.as_f64())
                .transpose()?
                .map(|y| y * sc);
            let ppu = get_kw(&call.args, "ppu")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(ppu_2d);
            let rig = bind_rigid_2d(name, root, &parts, density, gravity, ground_y, ppu)?;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "skeleton_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("skeleton_2d");
            let mut rig = Rig2D::new(name);
            rig.ppu = get_kw(&call.args, "ppu")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(ppu_2d);
            rig.ground_y = get_kw(&call.args, "ground_y")
                .map(|v| v.as_f64())
                .transpose()?
                .map(|y| y * sc);
            Ok(RuntimeVal::Rig2D(rig))
        }

        "biped_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("biped_2d");
            let style = get_kw(&call.args, "style")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("side");
            let mut rig = build_biped_2d(name, style);
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "quadruped_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("quadruped_2d");
            let mut rig = build_quadruped_2d(name);
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "ragdoll_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("ragdoll_2d");
            let mut rig = build_ragdoll_2d(name);
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "car_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("car_2d");
            let mut rig = build_car_2d(name);
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "plant_2d" => {
            let name = get_pos_or_kw(&call.args, 0, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("plant_2d");
            let mut rig = build_plant_2d(name);
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "bone" | "bone_2d" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("bone() expects name")?
                .as_str()?
                .to_string();
            let parent_id = if let Some(pn) = get_kw(&call.args, "parent").map(|v| v.as_str()).transpose()? {
                Some(rig.link_id(pn).ok_or_else(|| format!("unknown parent bone '{pn}'"))?)
            } else {
                None
            };
            let head = get_kw(&call.args, "head")
                .ok_or("bone() requires head=(x,y)")?
                .as_vec2()?
                * sc;
            let tail = get_kw(&call.args, "tail")
                .ok_or("bone() requires tail=(x,y)")?
                .as_vec2()?
                * sc;
            let z_order = get_kw(&call.args, "z_order")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                .round() as i32;
            let tag = get_kw(&call.args, "tag")
                .map(|v| v.as_str())
                .transpose()?
                .map(ToOwned::to_owned);
            let lid = rig.add_bone_world(name, parent_id, head, tail, z_order, tag);
            if let Some(r) = get_kw(&call.args, "radius").map(|v| v.as_f64()).transpose()? {
                let len = rig.links[lid.0].bone_length.unwrap_or(0.1);
                let mut m = Mesh2D::make_capsule(&rig.links[lid.0].name, r * sc, len, false, 10)
                    .transformed(&Transform2D::from_pos(Vec2::new(0.5 * len, 0.0)));
                if let Some(c) = parse_color_rgb(get_kw(&call.args, "color"))? {
                    m = m.with_color(c[0], c[1], c[2]);
                }
                rig.links[lid.0].mesh = Some(Arc::new(m));
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        "bind_skin_2d" | "bind_skin" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let mesh_name = get_pos_or_kw(&call.args, 0, "mesh")
                .ok_or("bind_skin_2d() requires mesh=\"part_name\"")?
                .as_str()?;
            let (mesh_arc, mesh_rest_world, default_z) = env
                .values()
                .find_map(|v| match v {
                    RuntimeVal::Assembly2D(parts) => parts.iter().find(|p| p.name == mesh_name).and_then(|p| {
                        p.mesh.clone().map(|m| (m, p.rest_world, p.z_order))
                    }),
                    _ => None,
                })
                .or_else(|| {
                    engine
                        .store
                        .current
                        .parts_2d
                        .get(mesh_name)
                        .cloned()
                        .map(|m| (m, Transform2D::IDENTITY, 0))
                })
                .ok_or_else(|| format!("2D mesh part '{mesh_name}' not found"))?;
            let method = match get_kw(&call.args, "method").map(|v| v.as_str()).transpose()? {
                Some("harmonic") => Skin2DMethod::Harmonic,
                _ => Skin2DMethod::Geodesic,
            };
            let res = get_kw(&call.args, "res")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(64.0) as usize;
            let stiffness = get_kw(&call.args, "stiffness")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.55);
            let cor = get_kw(&call.args, "cor")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(true);
            let mode = parse_deform_mode_2d(get_kw(&call.args, "mode"))?;
            let z_order = get_kw(&call.args, "z_order")
                .map(|v| v.as_f64())
                .transpose()?
                .map(|z| z as i32)
                .unwrap_or(default_z);
            let bone_filter = parse_str_list(get_kw(&call.args, "bones"))?;
            let joint_links: Vec<LinkId> = if bone_filter.is_empty() {
                rig.links.iter().map(|l| l.id).collect()
            } else {
                let mut ids = Vec::with_capacity(bone_filter.len());
                for bn in bone_filter {
                    ids.push(rig.link_id(&bn).ok_or_else(|| format!("unknown bone '{bn}'"))?);
                }
                ids
            };
            let sm = bind_skin_2d(
                &rig,
                mesh_arc,
                mesh_rest_world,
                &joint_links,
                &Skin2DConfig {
                    resolution: res,
                    stiffness,
                    method,
                    compute_cor: cor,
                    deform_mode: mode,
                    z_order,
                },
            )?;
            rig.skinned_meshes.push(sm);
            Ok(RuntimeVal::Rig2D(rig))
        }

        "joint" | "joint_2d" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("joint() requires name")?
                .as_str()?
                .to_string();
            let parent_n = get_kw(&call.args, "parent")
                .ok_or("joint() requires parent")?
                .as_str()?;
            let child_n = get_kw(&call.args, "child")
                .ok_or("joint() requires child")?
                .as_str()?;
            let parent = rig.link_id(parent_n).ok_or_else(|| format!("unknown link '{parent_n}'"))?;
            let child = rig.link_id(child_n).ok_or_else(|| format!("unknown link '{child_n}'"))?;
            let jtype = get_kw(&call.args, "type")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("revolute");
            let anchor = get_kw(&call.args, "at")
                .or_else(|| get_kw(&call.args, "anchor"))
                .map(|v| v.as_vec2())
                .transpose()?
                .map(|v| v * sc)
                .unwrap_or(rig.links[child.0].rest_world.pos);
            let axis = get_kw(&call.args, "axis")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::X);
            let damping = get_kw(&call.args, "damping")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.05);
            let compliance = get_kw(&call.args, "compliance")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0);

            let kind = match jtype {
                "fixed" => JointKind2D::Fixed,
                "weld" => JointKind2D::Weld { compliance },
                "revolute" | "hinge" => {
                    let range = get_kw(&call.args, "range")
                        .map(|v| v.as_pair_f64())
                        .transpose()?
                        .map(|(lo, hi)| (lo.to_radians(), hi.to_radians()));
                    JointKind2D::Revolute { range }
                }
                "prismatic" | "slider" => {
                    let range = get_kw(&call.args, "range")
                        .map(|v| v.as_pair_f64())
                        .transpose()?
                        .map(|(lo, hi)| (lo * sc, hi * sc));
                    JointKind2D::Prismatic { axis, range }
                }
                "distance" => {
                    let (min_d, max_d) = get_kw(&call.args, "range")
                        .map(|v| v.as_pair_f64())
                        .transpose()?
                        .map(|(a, b)| (a * sc, b * sc))
                        .unwrap_or_else(|| {
                            let d = rig.links[parent.0].rest_world.pos.distance(rig.links[child.0].rest_world.pos);
                            (d, d)
                        });
                    JointKind2D::Distance { min: min_d, max: max_d, compliance }
                }
                "spring" => {
                    let rest_len = get_kw(&call.args, "rest_len")
                        .map(|v| v.as_f64())
                        .transpose()?
                        .map(|v| v * sc)
                        .unwrap_or_else(|| {
                            rig.links[parent.0].rest_world.pos.distance(rig.links[child.0].rest_world.pos)
                        });
                    let stiffness = get_kw(&call.args, "stiffness")
                        .map(|v| v.as_f64())
                        .transpose()?
                        .unwrap_or(200.0);
                    JointKind2D::Spring { rest_len, stiffness, damping }
                }
                "wheel" => {
                    let stiffness = get_kw(&call.args, "stiffness")
                        .map(|v| v.as_f64())
                        .transpose()?
                        .unwrap_or(800.0);
                    let range = get_kw(&call.args, "range")
                        .map(|v| v.as_pair_f64())
                        .transpose()?
                        .map(|(a, b)| (a * sc, b * sc));
                    JointKind2D::Wheel {
                        axis,
                        suspension_stiffness: stiffness,
                        suspension_damping: damping,
                        range,
                    }
                }
                other => return Err(format!("unknown 2D joint type '{other}'")),
            };

            let jid = rig.add_joint_world(name, parent, child, kind, anchor, axis, damping);
            if let Some(mt) = get_kw(&call.args, "max_torque").map(|v| v.as_f64()).transpose()? {
                rig.joints[jid.0].max_torque = Some(mt);
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        "loop_pin" | "loop_pin_2d" | "loop_connect" | "loop_weld" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("loop_pin requires name")?
                .as_str()?
                .to_string();
            let an = get_kw(&call.args, "a").ok_or("loop_pin requires a=\"link\"")?.as_str()?;
            let bn = get_kw(&call.args, "b").ok_or("loop_pin requires b=\"link\"")?.as_str()?;
            let la = rig.link_id(an).ok_or_else(|| format!("unknown link '{an}'"))?;
            let lb = rig.link_id(bn).ok_or_else(|| format!("unknown link '{bn}'"))?;
            let (anchor_a, anchor_b) = if let Some(at_v) = get_kw(&call.args, "at") {
                let w = at_v.as_vec2()? * sc;
                (
                    rig.links[la.0].rest_world.inverse().transform_point(w),
                    rig.links[lb.0].rest_world.inverse().transform_point(w),
                )
            } else {
                let aa = get_kw(&call.args, "anchor_a")
                    .map(|v| v.as_vec2())
                    .transpose()?
                    .unwrap_or(Vec2::ZERO)
                    * sc;
                let ab = get_kw(&call.args, "anchor_b")
                    .map(|v| v.as_vec2())
                    .transpose()?
                    .unwrap_or(Vec2::ZERO)
                    * sc;
                (aa, ab)
            };
            let compliance = get_kw(&call.args, "compliance")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0);
            rig.add_contact_exclude(la, lb);
            if call.name == "loop_weld" {
                let rel_angle = bonedry_core::d2::angle_diff(
                    rig.links[la.0].rest_world.rot.angle(),
                    rig.links[lb.0].rest_world.rot.angle(),
                );
                rig.equalities.push(EqualityConstraint2D::WeldConnect {
                    name,
                    link_a: la,
                    anchor_a,
                    link_b: lb,
                    anchor_b,
                    rel_angle,
                    compliance,
                });
            } else {
                rig.equalities.push(EqualityConstraint2D::PinConnect {
                    name,
                    link_a: la,
                    anchor_a,
                    link_b: lb,
                    anchor_b,
                    compliance,
                });
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        "gear_couple" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("gear_couple requires name")?
                .as_str()?
                .to_string();
            let mn = get_kw(&call.args, "master").ok_or("gear_couple requires master")?.as_str()?;
            let sn = get_kw(&call.args, "slave").ok_or("gear_couple requires slave")?.as_str()?;
            let mj = rig.joint_id(mn).ok_or_else(|| format!("unknown joint '{mn}'"))?;
            let sj = rig.joint_id(sn).ok_or_else(|| format!("unknown joint '{sn}'"))?;
            let ratio = get_kw(&call.args, "ratio")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(-1.0);
            let phase_offset = get_kw(&call.args, "phase")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                .to_radians();
            rig.equalities.push(EqualityConstraint2D::GearCouple {
                name,
                master_joint: mj,
                slave_joint: sj,
                ratio,
                phase_offset,
                compliance: 0.0,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "piston" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("piston requires name")?
                .as_str()?
                .to_string();
            let bn = get_kw(&call.args, "base").ok_or("piston requires base")?.as_str()?;
            let tn = get_kw(&call.args, "target").ok_or("piston requires target")?.as_str()?;
            let bl = rig.link_id(bn).ok_or_else(|| format!("unknown link '{bn}'"))?;
            let tl = rig.link_id(tn).ok_or_else(|| format!("unknown link '{tn}'"))?;
            let ba = get_kw(&call.args, "base_anchor")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let ta = get_kw(&call.args, "target_anchor")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let stroke = get_kw(&call.args, "stroke")
                .map(|v| v.as_pair_f64())
                .transpose()?
                .map(|(a, b)| (a * sc, b * sc))
                .unwrap_or((0.05, 0.50));
            rig.equalities.push(EqualityConstraint2D::Piston {
                name,
                base_link: bl,
                base_anchor: ba,
                target_link: tl,
                target_anchor: ta,
                cylinder_link: bl,
                rod_link: tl,
                stroke_range: stroke,
                compliance: 0.0,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "ik_constraint" | "ik_2d" | "ik_constraint_2d" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("ik_constraint requires name")?
                .as_str()?
                .to_string();
            let bnames = parse_str_list(get_kw(&call.args, "bones"))?;
            let mut bones = Vec::with_capacity(bnames.len());
            for bn in bnames {
                bones.push(rig.link_id(&bn).ok_or_else(|| format!("unknown bone '{bn}'"))?);
            }
            let target_world = get_kw(&call.args, "target")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let bend_dir = match get_kw(&call.args, "bend") {
                Some(Value::Str(s)) => {
                    if s.eq_ignore_ascii_case("cw") || s == "-1" {
                        -1
                    } else {
                        1
                    }
                }
                Some(v) => {
                    if v.as_f64()? < 0.0 {
                        -1
                    } else {
                        1
                    }
                }
                None => 1,
            };
            let softness = get_kw(&call.args, "soft")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                * sc;
            let stretch = get_kw(&call.args, "stretch")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(false);
            let max_stretch = get_kw(&call.args, "max_stretch")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.35);
            let mix = get_kw(&call.args, "mix")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            let solver = parse_ik_solver_2d(get_kw(&call.args, "solver"))?;
            rig.ik_constraints.push(IkConstraint2D {
                name,
                bones,
                target_world,
                bend_dir,
                softness,
                stretch,
                max_stretch,
                mix,
                solver,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "path_constraint" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("path_constraint requires name")?
                .as_str()?
                .to_string();
            let bnames = parse_str_list(get_kw(&call.args, "bones"))?;
            let mut bones = Vec::with_capacity(bnames.len());
            for bn in bnames {
                bones.push(rig.link_id(&bn).ok_or_else(|| format!("unknown bone '{bn}'"))?);
            }
            let points = parse_vec2_list(get_kw(&call.args, "pts"), sc)?;
            let closed = get_kw(&call.args, "closed")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(false);
            let offset = get_kw(&call.args, "offset")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                * sc;
            let mix = get_kw(&call.args, "mix")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            rig.path_constraints.push(PathConstraint2D {
                name,
                bones,
                points,
                closed,
                position_offset: offset,
                spacing: PathSpacing2D::Length,
                mix,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "aim_constraint" | "transform_constraint" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("aim_constraint requires name")?
                .as_str()?
                .to_string();
            let bn = get_kw(&call.args, "bone").ok_or("requires bone")?.as_str()?;
            let tn = get_kw(&call.args, "target").ok_or("requires target")?.as_str()?;
            let bone = rig.link_id(bn).ok_or_else(|| format!("unknown bone '{bn}'"))?;
            let target = rig.link_id(tn).ok_or_else(|| format!("unknown target '{tn}'"))?;
            let mix = get_kw(&call.args, "mix")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            let offset_angle = get_kw(&call.args, "offset")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                .to_radians();
            rig.transform_constraints.push(TransformConstraint2D {
                name,
                bone,
                target,
                pos_mix: if call.name == "aim_constraint" { 0.0 } else { mix },
                rot_mix: mix,
                scale_mix: 0.0,
                aim: call.name == "aim_constraint",
                offset_angle,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "contact_exclude" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let an = get_pos_or_kw(&call.args, 0, "a").ok_or("contact_exclude requires a")?.as_str()?;
            let bn = get_pos_or_kw(&call.args, 1, "b").ok_or("contact_exclude requires b")?.as_str()?;
            let la = rig.link_id(an).ok_or_else(|| format!("unknown link '{an}'"))?;
            let lb = rig.link_id(bn).ok_or_else(|| format!("unknown link '{bn}'"))?;
            rig.add_contact_exclude(la, lb);
            Ok(RuntimeVal::Rig2D(rig))
        }

        "auto_inertia" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let density = get_kw(&call.args, "density")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(100.0);
            recompute_rig2d_inertia(&mut rig, density);
            Ok(RuntimeVal::Rig2D(rig))
        }

        // 2D <-> 3D Bridge operators
        "extrude_3d" => {
            let depth = get_kw(&call.args, "depth")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.05)
                * sc;
            match input {
                RuntimeVal::Rig2D(r2) => Ok(RuntimeVal::Rig(extrude_rig_2d_to_3d(&r2, depth))),
                RuntimeVal::ClipBuilder2D {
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
                } => {
                    ensure_clip_2d(
                        &rig,
                        &name,
                        duration,
                        fps,
                        looped,
                        &actuates,
                        &ik_tracks,
                        &keyframes,
                        &draw_orders,
                        &mut clip,
                    );
                    let rig3 = extrude_rig_2d_to_3d(&rig, depth);
                    let clip3 = clip.map(|c| extrude_clip_2d_to_3d(&rig, &c, depth));
                    Ok(RuntimeVal::ClipBuilder {
                        rig: rig3,
                        name,
                        duration,
                        fps,
                        looped,
                        actuates: Vec::new(),
                        clip: clip3,
                        lint_cfg: lc,
                    })
                }
                _ => Err("extrude_3d expects a 2D rig or 2D clip input".into()),
            }
        }

        "project_2d" => {
            let plane = get_pos_or_kw(&call.args, 0, "plane")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("xz");
            match input {
                RuntimeVal::Rig(r3) => Ok(RuntimeVal::Rig2D(project_rig_3d_to_2d(&r3, plane))),
                _ => Err("project_2d expects a 3D rig input".into()),
            }
        }

        // 2D Animation Pipeline
        "animate" | "animate_2d" => {
            let rig = expect_rig_2d(input, &call.name)?;
            let name = get_kw(&call.args, "name")
                .map(|v| v.as_str())
                .transpose()?
                .unwrap_or("clip_2d")
                .to_string();
            let duration = get_kw(&call.args, "duration")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(2.0);
            let fps = get_kw(&call.args, "fps")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(30.0);
            let looped = get_kw(&call.args, "loop")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(true);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: None,
                lint_cfg: lint_cfg.clone(),
            })
        }

        "simulate" | "simulate_2d" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("simulate_2d requires a 2D animate() pipeline".into());
            };
            let substeps = get_kw(&call.args, "substeps")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(12.0) as usize;
            let iters = get_kw(&call.args, "iterations")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(6.0) as usize;
            let damping = get_kw(&call.args, "damping")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.02);
            let contacts = get_kw(&call.args, "contacts")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(true);
            let gravity = get_kw(&call.args, "gravity")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(rig.gravity);

            // Optional motor speed for wheel/revolute joints (e.g. `drive="j_wheel_rear"`, `speed=-12`)
            let mut drives = HashMap::new();
            let max_torque = get_kw(&call.args, "max_torque")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(500.0);
            if let Some(jname) = get_kw(&call.args, "drive").map(|v| v.as_str()).transpose()? {
                let spd = get_kw(&call.args, "speed")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(-10.0);
                if jname == "wheels" {
                    for j in &rig.joints {
                        if matches!(j.kind, JointKind2D::Wheel { .. }) {
                            drives.insert(j.id, JointDrive2D::Velocity { target_vel: spd, max_torque });
                        }
                    }
                } else if let Some(jid) = rig.joint_id(jname) {
                    drives.insert(jid, JointDrive2D::Velocity { target_vel: spd, max_torque });
                }
            }
            let mut init_vels = HashMap::new();
            if let Some(push_v) = get_kw(&call.args, "impulse").map(|v| v.as_vec2()).transpose()? {
                let target_link = get_kw(&call.args, "target")
                    .map(|v| v.as_str())
                    .transpose()?
                    .and_then(|n| rig.link_id(n))
                    .unwrap_or(rig.root);
                init_vels.insert(target_link, (push_v, 0.0));
            }

            let cfg = XpbdConfig2D {
                substeps,
                iterations_per_substep: iters,
                velocity_damping: damping,
                angular_damping: damping * 1.5,
                gravity,
                enable_contacts: contacts,
                collision_margin: 0.0,
                contact_compliance: 0.0,
            };
            let sim_clip =
                generate_simulate_2d(&rig, &name, duration, fps, cfg, &init_vels, &drives);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped: false,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip: Some(sim_clip),
                lint_cfg: lc,
            })
        }

        "actuate" | "actuate_2d" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip: _,
                lint_cfg: lc,
            } = input
            else {
                return Err("actuate() requires a 2D animate() pipeline".into());
            };
            let jname = get_pos_or_kw(&call.args, 0, "joint")
                .ok_or("actuate() requires joint name")?
                .as_str()?;
            let jid = rig
                .joint_id(jname)
                .ok_or_else(|| format!("unknown 2D joint '{jname}'"))?;
            let is_linear = matches!(
                rig.joints[jid.0].kind,
                JointKind2D::Prismatic { .. } | JointKind2D::Wheel { .. }
            );
            let raw_from = get_kw(&call.args, "from")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0);
            let raw_to = get_kw(&call.args, "to")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(360.0);
            let (from, to) = if is_linear {
                (raw_from * sc, raw_to * sc)
            } else {
                (raw_from.to_radians(), raw_to.to_radians())
            };
            let ease = get_kw(&call.args, "ease")
                .map(|v| v.as_str())
                .transpose()?
                .map(EaseMode::parse)
                .unwrap_or(EaseMode::Smoothstep);
            let auto_cont = !is_linear && looped && ((raw_to - raw_from).abs() % 360.0).abs() < 1e-4 && (raw_to - raw_from).abs() >= 359.0;
            let continuous = get_kw(&call.args, "continuous")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(auto_cont);
            let cyclic = get_kw(&call.args, "cyclic")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(looped && !continuous);
            actuates.push(ActuateTarget2D {
                joint_id: jid,
                from,
                to,
                ease,
                cyclic,
                continuous,
            });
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
                clip: None,
                lint_cfg: lc,
            })
        }

        "ik_track" | "ik_track_2d" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                mut ik_tracks,
                keyframes,
                draw_orders,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("ik_track() requires a 2D animate() pipeline".into());
            };
            let lname = get_pos_or_kw(&call.args, 0, "link")
                .ok_or("ik_track requires link name")?
                .as_str()?;
            let lid = rig.link_id(lname).ok_or_else(|| format!("unknown link '{lname}'"))?;
            let default_tip = Vec2::new(rig.links[lid.0].bone_length.unwrap_or(0.0), 0.0);
            let tip_local = get_kw(&call.args, "tip")
                .map(|v| v.as_vec2())
                .transpose()?
                .map(|v| v * sc)
                .unwrap_or(default_tip);
            let path = parse_vec2_list(get_kw(&call.args, "path"), sc)?;
            if path.is_empty() {
                return Err("ik_track requires non-empty path=[(x,y), ...]".into());
            }
            let solver = parse_ik_solver_2d(get_kw(&call.args, "solver"))?;
            let bend_dir = get_kw(&call.args, "bend")
                .map(|v| v.as_f64())
                .transpose()?
                .map(|b| if b < 0.0 { -1 } else { 1 })
                .unwrap_or(1);
            let softness = get_kw(&call.args, "soft")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0)
                * sc;
            let stretch = get_kw(&call.args, "stretch")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(false);
            let max_stretch = get_kw(&call.args, "max_stretch")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.35);
            let posture_weight = get_kw(&call.args, "posture_weight")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.04);
            let avoid = get_kw(&call.args, "avoid_collisions")
                .map(|v| v.as_bool())
                .transpose()?
                .unwrap_or(false);

            ik_tracks.push(IkTrack2DSpec {
                link: lid,
                tip_local,
                path,
                solver,
                bend_dir,
                softness,
                stretch,
                max_stretch,
                posture_weight,
            });
            let mut clip =
                generate_ik_track_multi_2d(&rig, &name, duration, fps, looped, &ik_tracks);
            if avoid {
                let _ = resolve_clip_collisions_2d(
                    &rig,
                    &mut clip,
                    &CollisionResolveConfig2D::default(),
                );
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
                clip: Some(clip),
                lint_cfg: lc,
            })
        }

        "walk_cycle" | "walk_cycle_2d" => {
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
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("walk_cycle() requires a 2D animate() pipeline".into());
            };
            let mut wcfg = WalkCycle2DConfig::default();
            if let Some(v) = get_kw(&call.args, "stride").map(|v| v.as_f64()).transpose()? {
                wcfg.stride_m = v * sc;
            }
            if let Some(v) = get_kw(&call.args, "speed").map(|v| v.as_f64()).transpose()? {
                wcfg.speed_mps = v;
            }
            if let Some(v) = get_kw(&call.args, "step_height").map(|v| v.as_f64()).transpose()? {
                wcfg.step_height_m = v * sc;
            }
            if let Some(v) = get_kw(&call.args, "bounce").map(|v| v.as_f64()).transpose()? {
                wcfg.bounce_m = v * sc;
            }
            if let Some(v) = get_kw(&call.args, "lean").map(|v| v.as_f64()).transpose()? {
                wcfg.forward_lean_rad = v;
            }
            if let Some(v) = get_kw(&call.args, "soft").map(|v| v.as_f64()).transpose()? {
                wcfg.softness = v * sc;
            }
            let clip = generate_walk_cycle_2d(&rig, &name, duration, fps, looped, &wcfg);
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
                clip: Some(clip),
                lint_cfg: lc,
            })
        }

        "jump_cycle" | "jump_cycle_2d" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("jump_cycle() requires a 2D animate() pipeline".into());
            };
            let h = get_kw(&call.args, "height")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.65)
                * sc;
            let clip = generate_jump_cycle_2d(&rig, &name, duration, fps, h);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped: false,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip: Some(clip),
                lint_cfg: lc,
            })
        }

        "wind_sway" | "wind_sway_2d" => {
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
                lint_cfg: lc,
                ..
            } = input
            else {
                return Err("wind_sway() requires a 2D animate() pipeline".into());
            };
            let speed = get_kw(&call.args, "speed")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(5.0);
            let gust_hz = get_kw(&call.args, "gust_hz")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            let stiffness = get_kw(&call.args, "stiffness")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(1.0);
            let clip =
                generate_wind_sway_2d(&rig, &name, duration, fps, looped, speed, gust_hz, stiffness);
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
                clip: Some(clip),
                lint_cfg: lc,
            })
        }

        name if crate::engine_2d_gamedev::is_gamedev_2d_op(name) => {
            crate::engine_2d_gamedev::eval_gamedev_call_2d(engine, call, input, env, units_scale, ppu_2d)
        }

        "secondary_chain" | "secondary_chain_2d" => {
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
                return Err("secondary_chain() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let bnames = parse_str_list(
                get_kw(&call.args, "bones").or_else(|| get_kw(&call.args, "links")),
            )?;
            let mut chain = Vec::with_capacity(bnames.len());
            let mut legacy_cape_only = !bnames.is_empty();
            for bn in &bnames {
                if let Some(id) = rig.link_id(bn) {
                    chain.push(id);
                    legacy_cape_only = false;
                } else if !bn.starts_with("cape_") {
                    return Err(format!("unknown bone '{bn}'"));
                }
            }
            let halflife = get_kw(&call.args, "halflife")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.08);
            let gravity = get_kw(&call.args, "gravity")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(rig.gravity);
            let wind = get_kw(&call.args, "wind")
                .map(|v| v.as_vec2())
                .transpose()?
                .unwrap_or(Vec2::ZERO);
            if let Some(ref mut c) = clip {
                if !chain.is_empty() {
                    apply_secondary_chain_2d(&rig, c, &chain, halflife, gravity, wind);
                } else if legacy_cape_only && !rig.cloths.is_empty() {
                    simulate_cloth_2d(
                        &rig,
                        c,
                        &ClothSim2DConfig {
                            gravity,
                            wind,
                            ..ClothSim2DConfig::default()
                        },
                    );
                }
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

        "squash_stretch" => {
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
                return Err("squash_stretch() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let bnames = parse_str_list(get_kw(&call.args, "bones"))?;
            let mut ids = Vec::with_capacity(bnames.len());
            for bn in bnames {
                ids.push(rig.link_id(&bn).ok_or_else(|| format!("unknown bone '{bn}'"))?);
            }
            let amount = get_kw(&call.args, "amount")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.15);
            if let Some(ref mut c) = clip {
                apply_squash_stretch_2d(&rig, c, &ids, amount);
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

        "keyframe" | "keyframe_2d" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                mut keyframes,
                draw_orders,
                clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("keyframe() requires a 2D animate() pipeline".into());
            };
            let time = get_kw(&call.args, "time")
                .or_else(|| get_kw(&call.args, "t"))
                .ok_or("keyframe requires time=T")?
                .as_f64()?;
            let lname = get_kw(&call.args, "link")
                .or_else(|| get_kw(&call.args, "bone"))
                .ok_or("keyframe requires link=\"name\"")?
                .as_str()?;
            let lid = rig.link_id(lname).ok_or_else(|| format!("unknown link '{lname}'"))?;
            let pos = get_kw(&call.args, "at")
                .map(|v| v.as_vec2())
                .transpose()?
                .map(|v| v * sc);
            let angle = get_kw(&call.args, "angle")
                .map(|v| v.as_f64())
                .transpose()?
                .map(f64::to_radians);
            let scale = get_kw(&call.args, "scale").map(|v| v.as_vec2()).transpose()?;
            let shear = get_kw(&call.args, "shear")
                .map(|v| v.as_vec2())
                .transpose()?
                .map(|s| Vec2::new(s.x.to_radians(), s.y.to_radians()));
            let ease = get_kw(&call.args, "ease")
                .map(|v| v.as_str())
                .transpose()?
                .map(EaseMode::parse)
                .unwrap_or(EaseMode::Smoothstep);
            keyframes.push(Keyframe2DSpec {
                time,
                link: lid,
                pos,
                angle,
                scale,
                shear,
                ease,
            });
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

        "draw_order" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                mut draw_orders,
                clip,
                lint_cfg: lc,
            } = input
            else {
                return Err("draw_order() requires a 2D animate() pipeline".into());
            };
            let time = get_kw(&call.args, "time")
                .or_else(|| get_kw(&call.args, "t"))
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.0);
            let names = parse_str_list(get_kw(&call.args, "order"))?;
            let mut order = Vec::with_capacity(names.len());
            for ln in names {
                order.push(rig.link_id(&ln).ok_or_else(|| format!("unknown link '{ln}'"))?);
            }
            draw_orders.push(DrawOrderEvent2D { time, order });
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

        "smooth" => {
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
                return Err("smooth() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let halflife = get_kw(&call.args, "halflife")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.06);
            if let Some(ref mut c) = clip {
                smooth_clip_spring_2d(c, halflife);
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

        "transition" | "transition_2d" => {
            let a_name = get_pos_or_kw(&call.args, 0, "a")
                .ok_or("transition expects clip A name")?
                .as_str()?;
            let b_name = get_pos_or_kw(&call.args, 1, "b")
                .ok_or("transition expects clip B name")?
                .as_str()?;
            let dur = get_kw(&call.args, "duration")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.25);
            let (rig, clip_a) = match env.get(a_name) {
                Some(RuntimeVal::ClipBuilder2D { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                _ => return Err(format!("2D clip '{a_name}' not found")),
            };
            let clip_b = match env.get(b_name) {
                Some(RuntimeVal::ClipBuilder2D { clip: Some(c), .. }) => c.clone(),
                _ => return Err(format!("2D clip '{b_name}' not found")),
            };
            let merged = transition_inertial_quintic_2d(&clip_a, &clip_b, "transition_2d", dur);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: merged.name.clone(),
                duration: merged.duration,
                fps: merged.fps,
                looped: false,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(merged),
                lint_cfg: lint_cfg.clone(),
            })
        }

        "policy_rollout" | "policy_blend" => {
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
                return Err(format!("{} requires a 2D animate() pipeline", call.name));
            };
            let pol_path = get_pos_or_kw(&call.args, 0, "policy")
                .ok_or("policy_rollout/policy_blend requires .bdpol.json path")?
                .as_str()?;
            let bytes = engine.read_input_bytes_pub(pol_path, base_dir)?;
            let pol_str = String::from_utf8(bytes).map_err(|e| e.to_string())?;
            let policy = PolicyMlp::from_json_str(&pol_str)?;
            let seed = get_kw(&call.args, "seed")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(42.0) as u64;
            let ee = get_kw(&call.args, "end_effector")
                .map(|v| v.as_str())
                .transpose()?
                .and_then(|n| rig.link_id(n));
            let targets = parse_vec2_list(get_kw(&call.args, "targets"), sc)?;

            let out_clip = if call.name == "policy_blend" {
                ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
                let rl_dur = get_kw(&call.args, "duration")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(2.0);
                let blend = get_kw(&call.args, "blend")
                    .map(|v| v.as_f64())
                    .transpose()?
                    .unwrap_or(0.25);
                let up = clip.as_ref().expect("ensure_clip_2d initialized clip");
                blend_rig2d_policy(&rig, up, &policy, &name, rl_dur, blend, seed, ee, &targets)
            } else {
                rollout_rig2d_policy(&rig, &policy, &name, duration, fps, seed, ee, &targets)
            };
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: out_clip.name.clone(),
                duration: out_clip.duration,
                fps: out_clip.fps,
                looped: false,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip: Some(out_clip),
                lint_cfg: lc,
            })
        }

        "avoid_collisions" | "avoid_collisions_2d" => {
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
                return Err("avoid_collisions requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
            let margin = get_kw(&call.args, "margin")
                .map(|v| v.as_f64())
                .transpose()?
                .unwrap_or(0.004)
                * sc;
            if let Some(ref mut c) = clip {
                let _ = resolve_clip_collisions_2d(
                    &rig,
                    c,
                    &CollisionResolveConfig2D {
                        margin,
                        ..CollisionResolveConfig2D::default()
                    },
                );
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

        "lint" | "lint_2d" => {
            if let Some(v) = get_kw(&call.args, "swept_collision").map(|v| v.as_bool()).transpose()? {
                lint_cfg.check_swept_collision = v;
            }
            if let Some(v) = get_kw(&call.args, "ldlj").map(|v| v.as_bool()).transpose()? {
                lint_cfg.check_ldlj = v;
            }
            if let Some(v) = get_kw(&call.args, "loop_closure").map(|v| v.as_bool()).transpose()? {
                lint_cfg.check_loops = v;
            }
            if let Some(v) = get_kw(&call.args, "foot_slide").map(|v| v.as_bool()).transpose()? {
                lint_cfg.check_foot_slide = v;
            }
            if let Some(v) = get_kw(&call.args, "skin_fold")
                .or_else(|| get_kw(&call.args, "skin_collapse"))
                .map(|v| v.as_bool())
                .transpose()?
            {
                lint_cfg.check_skin_collapse = v;
            }
            Ok(input)
        }

        "export" => {
            let (rig, clip_opt) = match input {
                RuntimeVal::Rig2D(r) => (r, None),
                RuntimeVal::ClipBuilder2D {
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
                    ..
                } => {
                    ensure_clip_2d(&rig, &name, duration, fps, looped, &actuates, &ik_tracks, &keyframes, &draw_orders, &mut clip);
                    (rig, clip)
                }
                _ => return Err("export() requires a 2D rig or clip".into()),
            };
            let out_list = parse_str_list(get_kw(&call.args, "out"))?;
            let lint_rep = lint_rig_and_clip_2d(&rig, clip_opt.as_ref(), lint_cfg, engine.registry.lint_rules());
            for raw in out_list {
                let p = PathBuf::from(&raw);
                let full = match base_dir {
                    Some(bd) if p.is_relative() => bd.join(&p),
                    _ => p,
                };
                let ctx = ExportContext2D {
                    rig: &rig,
                    clip: clip_opt.as_ref(),
                    lint: Some(&lint_rep),
                    requested_path: full,
                };
                pending_artifacts.extend(engine.registry.export_2d(&ctx)?);
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        other => Err(format!("unsupported 2D operator '{other}'")),
    }
}

pub(crate) fn expect_rig_2d(val: RuntimeVal, op: &str) -> Result<Rig2D, String> {
    match val {
        RuntimeVal::Rig2D(r) => Ok(r),
        _ => Err(format!("{op} requires a 2D rig input")),
    }
}
