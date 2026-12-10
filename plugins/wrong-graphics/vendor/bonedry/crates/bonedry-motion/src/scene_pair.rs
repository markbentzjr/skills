//! Multi-Character Synced Choreography (`pair_scene`) for 3D & 2D:
//! Composes two rigs + clips (including skinned meshes, cloth garments, equipped weapons, sockets,
//! hitboxes, smear arcs, and events) into one unified `(Rig, Clip)`, automatically syncing
//! Character B's reaction/collapse to Character A's first active attack hitbox timestamp!

use bonedry_core::{
    AnimEvent, Clip, Clip2D, ClothGarment2D, ClothGarment3D, ClothPin2D, ClothPin3D, ClothTrack2D,
    ClothTrack3D, EquippedProp2D, EquippedProp3D, HitboxKind, HitboxWindow2D, HitboxWindow3D,
    JointId, LinkId, LinkTrack, LinkTrack2D, Quat, Rig2D, RigGraph, SkinBinding, SkinnedMesh,
    SkinnedMesh2D, SlotSwap2D, SmearArc2D, SmearArc3D, Socket2D, Socket3D, Transform, Transform2D,
    Vec2, Vec3,
};

/// Compose two 3D characters `(rig_a, clip_a)` and `(rig_b, clip_b)` into a single synchronized
/// multi-character 3D scene `(RigGraph, Clip)`. When `sync_b_at_hitbox` is true, `clip_b` holds its
/// initial pose until `clip_a`'s first `HitboxKind::Hitbox` `start_time`, then plays cleanly!
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn compose_pair_scene_3d(
    rig_a: &RigGraph,
    clip_a: &Clip,
    offset_a: Vec3,
    yaw_a_deg: f64,
    rig_b: &RigGraph,
    clip_b: &Clip,
    offset_b: Vec3,
    yaw_b_deg: f64,
    sync_b_at_hitbox: bool,
    name: impl Into<String>,
) -> (RigGraph, Clip) {
    let scene_name = name.into();
    let tf_a = Transform::from_pos_rot(offset_a, Quat::from_axis_angle(Vec3::Z, yaw_a_deg.to_radians()));
    let tf_b = Transform::from_pos_rot(offset_b, Quat::from_axis_angle(Vec3::Z, yaw_b_deg.to_radians()));

    let b_delay = if sync_b_at_hitbox {
        clip_a
            .hitboxes
            .iter()
            .find(|h| h.kind == HitboxKind::Hitbox)
            .map(|h| h.start_time)
            .unwrap_or(0.0)
    } else {
        0.0
    };

    let fps = clip_a.fps.max(clip_b.fps).max(24.0);
    let dur = clip_a.duration.max(b_delay + clip_b.duration).max(0.5);

    let mut rig = RigGraph::new(scene_name.clone());
    let mut clip = Clip::new(scene_name, dur, fps, false);
    let nf = clip.num_frames();

    let mut append_actor = |prefix: &str, src_rig: &RigGraph, src_clip: &Clip, root_tf: Transform, delay: f64| {
        let link_off = rig.links.len();
        let joint_off = rig.joints.len();

        for l in &src_rig.links {
            let mut nl = l.clone();
            nl.id = LinkId(l.id.0 + link_off);
            nl.name = format!("{prefix}_{}", l.name);
            nl.rest_world = root_tf.compose(&l.rest_world);
            if let SkinBinding::Rigid { link_id } = &mut nl.skin {
                *link_id = nl.id;
            }
            rig.links.push(nl);
        }
        for j in &src_rig.joints {
            let mut nj = j.clone();
            nj.id = JointId(j.id.0 + joint_off);
            nj.name = format!("{prefix}_{}", j.name);
            nj.parent = LinkId(j.parent.0 + link_off);
            nj.child = LinkId(j.child.0 + link_off);
            rig.joints.push(nj);
        }
        for sm in &src_rig.skinned_meshes {
            let mut nsm = SkinnedMesh {
                name: format!("{prefix}_{}", sm.name),
                mesh: sm.mesh.clone(),
                rest_world: root_tf.compose(&sm.rest_world),
                joint_links: sm.joint_links.iter().map(|id| LinkId(id.0 + link_off)).collect(),
                inverse_bind_transforms: sm.inverse_bind_transforms.clone(),
                joints: sm.joints.clone(),
                weights: sm.weights.clone(),
                cor_centers: sm.cor_centers.clone(),
                deform_mode: sm.deform_mode,
            };
            // Keep inverse_bind_transforms consistent with transformed rest pose:
            // (root_tf * bone_rest)^-1 * (root_tf * mesh_rest) == bone_rest^-1 * mesh_rest!
            let _ = &mut nsm;
            rig.skinned_meshes.push(nsm);
        }
        for sock in &src_rig.sockets {
            rig.sockets.push(Socket3D {
                name: format!("{prefix}_{}", sock.name),
                parent: LinkId(sock.parent.0 + link_off),
                local_offset: sock.local_offset,
                local_rot: sock.local_rot,
                scale: sock.scale,
            });
        }
        for ep in &src_rig.equipped_props {
            rig.equipped_props.push(EquippedProp3D {
                name: format!("{prefix}_{}", ep.name),
                socket_name: format!("{prefix}_{}", ep.socket_name),
                parent: LinkId(ep.parent.0 + link_off),
                local_offset: ep.local_offset,
                local_rot: ep.local_rot,
                mesh: ep.mesh.clone(),
                base_local: ep.base_local,
                tip_local: ep.tip_local,
                offhand_grip_local: ep.offhand_grip_local,
            });
        }
        for cl in &src_rig.cloths {
            let cname = format!("{prefix}_{}", cl.name);
            let rest_positions: Vec<Vec3> = cl
                .rest_positions
                .iter()
                .map(|&p| root_tf.transform_point(p))
                .collect();
            let pins: Vec<ClothPin3D> = cl
                .pins
                .iter()
                .map(|p| ClothPin3D {
                    vertex: p.vertex,
                    link: LinkId(p.link.0 + link_off),
                    local_offset: p.local_offset,
                })
                .collect();
            rig.cloths.push(ClothGarment3D {
                name: cname.clone(),
                rest_positions,
                triangles: cl.triangles.clone(),
                uvs: cl.uvs.clone(),
                color: cl.color,
                pins,
                material: cl.material,
            });
            // Resample cloth track onto unified timeline
            let mut frames = Vec::with_capacity(nf);
            for &t in &clip.times {
                let lt = (t - delay).clamp(0.0, src_clip.duration);
                let verts = src_clip
                    .sample_cloth_positions(&cl.name, lt)
                    .unwrap_or_else(|| cl.rest_positions.clone());
                frames.push(verts.into_iter().map(|p| root_tf.transform_point(p)).collect());
            }
            clip.cloth_tracks.push(ClothTrack3D {
                garment_name: cname,
                frames,
            });
        }

        // Resample link tracks onto unified timeline
        for l in &src_rig.links {
            let mut positions = Vec::with_capacity(nf);
            let mut rotations = Vec::with_capacity(nf);
            let mut scales = Vec::with_capacity(nf);
            for &t in &clip.times {
                let lt = (t - delay).clamp(0.0, src_clip.duration);
                let pose = src_clip.sample_link_pose(l.id, lt).unwrap_or(l.rest_world);
                let w = root_tf.compose(&pose);
                let q = if let Some(&prev_q) = rotations.last() {
                    if w.rot.dot(prev_q) < 0.0 {
                        Quat::from_xyzw(-w.rot.x, -w.rot.y, -w.rot.z, -w.rot.w)
                    } else {
                        w.rot
                    }
                } else {
                    w.rot
                };
                positions.push(w.pos);
                rotations.push(q);
                scales.push(w.scale);
            }
            clip.link_tracks.push(LinkTrack {
                link_id: LinkId(l.id.0 + link_off),
                link_name: format!("{prefix}_{}", l.name),
                positions,
                rotations,
                scales,
            });
        }
        for ev in &src_clip.events {
            clip.events.push(AnimEvent {
                time: ev.time + delay,
                name: format!("{prefix}_{}", ev.name),
                value: ev.value.clone(),
            });
        }
        for hb in &src_clip.hitboxes {
            clip.hitboxes.push(HitboxWindow3D {
                name: format!("{prefix}_{}", hb.name),
                bone: LinkId(hb.bone.0 + link_off),
                start_time: hb.start_time + delay,
                end_time: hb.end_time + delay,
                local_offset: hb.local_offset,
                radius: hb.radius,
                damage: hb.damage,
                kind: hb.kind,
            });
        }
        for sm in &src_clip.smear_arcs {
            clip.smear_arcs.push(SmearArc3D {
                name: format!("{prefix}_{}", sm.name),
                bone: LinkId(sm.bone.0 + link_off),
                start_time: sm.start_time + delay,
                end_time: sm.end_time + delay,
                base_local: sm.base_local,
                tip_local: sm.tip_local,
                color: sm.color,
            });
        }
    };

    append_actor("a", rig_a, clip_a, tf_a, 0.0);
    append_actor("b", rig_b, clip_b, tf_b, b_delay);
    (rig, clip)
}

/// Compose two 2D characters `(rig_a, clip_a)` and `(rig_b, clip_b)` into a single synchronized
/// multi-character 2D duel/interaction scene `(Rig2D, Clip2D)`. Supports `flip_b = true` to mirror
/// Character B horizontally so the two characters face each other!
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn compose_pair_scene_2d(
    rig_a: &Rig2D,
    clip_a: &Clip2D,
    offset_a: Vec2,
    flip_a: bool,
    rig_b: &Rig2D,
    clip_b: &Clip2D,
    offset_b: Vec2,
    flip_b: bool,
    sync_b_at_hitbox: bool,
    name: impl Into<String>,
) -> (Rig2D, Clip2D) {
    let scene_name = name.into();
    let b_delay = if sync_b_at_hitbox {
        clip_a
            .hitboxes
            .iter()
            .find(|h| h.kind == HitboxKind::Hitbox)
            .map(|h| h.start_time)
            .unwrap_or(0.0)
    } else {
        0.0
    };

    let fps = clip_a.fps.max(clip_b.fps).max(24.0);
    let dur = clip_a.duration.max(b_delay + clip_b.duration).max(0.5);

    let mut rig = Rig2D::new(scene_name.clone());
    rig.ppu = rig_a.ppu;
    rig.ground_y = rig_a.ground_y.or(rig_b.ground_y);
    let mut clip = Clip2D::new(scene_name, dur, fps, false);
    clip.is_physics_sim = clip_a.is_physics_sim || clip_b.is_physics_sim;
    let nf = clip.num_frames();

    let xform_pt = |p: Vec2, off: Vec2, flip: bool| -> Vec2 {
        if flip {
            Vec2::new(off.x - p.x, off.y + p.y)
        } else {
            off + p
        }
    };
    let xform_ang = |a: f64, flip: bool| -> f64 {
        if flip {
            std::f64::consts::PI - a
        } else {
            a
        }
    };

    let mut append_actor = |prefix: &str, src_rig: &Rig2D, src_clip: &Clip2D, off: Vec2, flip: bool, delay: f64| {
        let link_off = rig.links.len();
        let joint_off = rig.joints.len();

        for l in &src_rig.links {
            let mut nl = l.clone();
            nl.id = LinkId(l.id.0 + link_off);
            nl.name = format!("{prefix}_{}", l.name);
            nl.rest_world = Transform2D::from_pos_angle(
                xform_pt(l.rest_world.pos, off, flip),
                xform_ang(l.rest_world.rot.angle(), flip),
            );
            // Flip local mesh Y when horizontally mirroring a local +X bone so eye & limb silhouette stay outward!
            if flip {
                if let Some(ref m) = nl.mesh {
                    let mut nm = (**m).clone();
                    for p in &mut nm.positions {
                        p.y = -p.y;
                    }
                    for o in &mut nm.outline {
                        o.y = -o.y;
                    }
                    for tri in &mut nm.indices {
                        tri.swap(1, 2);
                    }
                    nl.mesh = Some(std::sync::Arc::new(nm));
                }
            }
            rig.links.push(nl);
        }
        for j in &src_rig.joints {
            let mut nj = j.clone();
            nj.id = JointId(j.id.0 + joint_off);
            nj.name = format!("{prefix}_{}", j.name);
            nj.parent = LinkId(j.parent.0 + link_off);
            nj.child = LinkId(j.child.0 + link_off);
            rig.joints.push(nj);
        }
        for sm in &src_rig.skinned_meshes {
            rig.skinned_meshes.push(SkinnedMesh2D {
                name: format!("{prefix}_{}", sm.name),
                mesh: sm.mesh.clone(),
                rest_world: Transform2D::from_pos_angle(
                    xform_pt(sm.rest_world.pos, off, flip),
                    xform_ang(sm.rest_world.rot.angle(), flip),
                ),
                joint_links: sm.joint_links.iter().map(|id| LinkId(id.0 + link_off)).collect(),
                inverse_bind_transforms: sm.inverse_bind_transforms.clone(),
                joints: sm.joints.clone(),
                weights: sm.weights.clone(),
                cor_centers: sm.cor_centers.clone(),
                deform_mode: sm.deform_mode,
                z_order: sm.z_order,
            });
        }
        for sock in &src_rig.sockets {
            rig.sockets.push(Socket2D {
                name: format!("{prefix}_{}", sock.name),
                parent: LinkId(sock.parent.0 + link_off),
                local_offset: Vec2::new(sock.local_offset.x, if flip { -sock.local_offset.y } else { sock.local_offset.y }),
                local_angle: if flip { -sock.local_angle } else { sock.local_angle },
                scale: sock.scale,
            });
        }
        for ep in &src_rig.equipped_props {
            let mut mesh = (*ep.mesh).clone();
            if flip {
                for p in &mut mesh.positions {
                    p.y = -p.y;
                }
                for o in &mut mesh.outline {
                    o.y = -o.y;
                }
                for tri in &mut mesh.indices {
                    tri.swap(1, 2);
                }
            }
            rig.equipped_props.push(EquippedProp2D {
                name: format!("{prefix}_{}", ep.name),
                socket_name: format!("{prefix}_{}", ep.socket_name),
                parent: LinkId(ep.parent.0 + link_off),
                local_offset: Vec2::new(ep.local_offset.x, if flip { -ep.local_offset.y } else { ep.local_offset.y }),
                local_angle: if flip { -ep.local_angle } else { ep.local_angle },
                mesh: std::sync::Arc::new(mesh),
                base_local: Vec2::new(ep.base_local.x, if flip { -ep.base_local.y } else { ep.base_local.y }),
                tip_local: Vec2::new(ep.tip_local.x, if flip { -ep.tip_local.y } else { ep.tip_local.y }),
                offhand_grip_local: ep.offhand_grip_local.map(|g| Vec2::new(g.x, if flip { -g.y } else { g.y })),
                z_order: ep.z_order,
            });
        }
        for cl in &src_rig.cloths {
            let cname = format!("{prefix}_{}", cl.name);
            let rest_positions: Vec<Vec2> = cl
                .rest_positions
                .iter()
                .map(|&p| xform_pt(p, off, flip))
                .collect();
            let pins: Vec<ClothPin2D> = cl
                .pins
                .iter()
                .map(|p| ClothPin2D {
                    vertex: p.vertex,
                    link: LinkId(p.link.0 + link_off),
                    local_offset: Vec2::new(p.local_offset.x, if flip { -p.local_offset.y } else { p.local_offset.y }),
                })
                .collect();
            let mut tris = cl.triangles.clone();
            if flip {
                for tri in &mut tris {
                    tri.swap(1, 2);
                }
            }
            rig.cloths.push(ClothGarment2D {
                name: cname.clone(),
                rest_positions,
                triangles: tris,
                outline_indices: cl.outline_indices.clone(),
                uvs: cl.uvs.clone(),
                color: cl.color,
                stroke: cl.stroke,
                z_order: cl.z_order,
                pins,
                material: cl.material,
            });
            let mut frames = Vec::with_capacity(nf);
            for &t in &clip.times {
                let lt = (t - delay).clamp(0.0, src_clip.duration);
                let verts = src_clip
                    .sample_cloth_positions(&cl.name, lt)
                    .unwrap_or_else(|| cl.rest_positions.clone());
                frames.push(verts.into_iter().map(|p| xform_pt(p, off, flip)).collect());
            }
            clip.cloth_tracks.push(ClothTrack2D {
                garment_name: cname,
                frames,
            });
        }

        for l in &src_rig.links {
            let mut positions = Vec::with_capacity(nf);
            let mut angles = Vec::with_capacity(nf);
            let mut scales = Vec::with_capacity(nf);
            let mut shears = Vec::with_capacity(nf);
            for &t in &clip.times {
                let lt = (t - delay).clamp(0.0, src_clip.duration);
                let pose = src_clip.sample_link_pose(l.id, lt).unwrap_or(l.rest_world);
                positions.push(xform_pt(pose.pos, off, flip));
                angles.push(xform_ang(pose.rot.angle(), flip));
                scales.push(pose.scale);
                shears.push(pose.shear);
            }
            clip.link_tracks.push(LinkTrack2D {
                link_id: LinkId(l.id.0 + link_off),
                link_name: format!("{prefix}_{}", l.name),
                positions,
                angles,
                scales,
                shears,
            });
        }
        for ev in &src_clip.events {
            clip.events.push(AnimEvent {
                time: ev.time + delay,
                name: format!("{prefix}_{}", ev.name),
                value: ev.value.clone(),
            });
        }
        for hb in &src_clip.hitboxes {
            clip.hitboxes.push(HitboxWindow2D {
                name: format!("{prefix}_{}", hb.name),
                bone: LinkId(hb.bone.0 + link_off),
                start_time: hb.start_time + delay,
                end_time: hb.end_time + delay,
                local_offset: Vec2::new(hb.local_offset.x, if flip { -hb.local_offset.y } else { hb.local_offset.y }),
                radius: hb.radius,
                damage: hb.damage,
                kind: hb.kind,
            });
        }
        for sm in &src_clip.smear_arcs {
            clip.smear_arcs.push(SmearArc2D {
                name: format!("{prefix}_{}", sm.name),
                bone: LinkId(sm.bone.0 + link_off),
                start_time: sm.start_time + delay,
                end_time: sm.end_time + delay,
                base_local: Vec2::new(sm.base_local.x, if flip { -sm.base_local.y } else { sm.base_local.y }),
                tip_local: Vec2::new(sm.tip_local.x, if flip { -sm.tip_local.y } else { sm.tip_local.y }),
                color: sm.color,
            });
        }
        for sw in &src_clip.slot_swaps {
            clip.slot_swaps.push(SlotSwap2D {
                time: sw.time + delay,
                slot: format!("{prefix}_{}", sw.slot),
                attachment: sw.attachment.clone(),
            });
        }
    };

    append_actor("a", rig_a, clip_a, offset_a, flip_a, 0.0);
    append_actor("b", rig_b, clip_b, offset_b, flip_b, b_delay);
    (rig, clip)
}
