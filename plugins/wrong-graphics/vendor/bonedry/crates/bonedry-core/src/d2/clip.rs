use crate::d2::cloth::ClothTrack2D;
use crate::d2::math::{Aabb2, Rot2, Transform2D, Vec2};
use crate::d2::rig::Rig2D;
use crate::gamedev::{
    AnimEvent, FacialTrack, HitboxWindow2D, RootMotionMode, SlotSwap2D, SmearArc2D,
    StateMachineSpec,
};
use crate::rig::{JointId, LinkId};
use serde::{Deserialize, Serialize};

/// Per-link sampled 2D transform track (angles stored unwrapped in radians for smooth interpolation).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LinkTrack2D {
    pub link_id: LinkId,
    pub link_name: String,
    pub positions: Vec<Vec2>,
    /// Unwrapped orientation angle in radians (no ±pi wrap discontinuity!).
    pub angles: Vec<f64>,
    pub scales: Vec<Vec2>,
    pub shears: Vec<Vec2>,
}

/// Per-joint scalar coordinate track (radians for revolute, meters for prismatic/distance).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointTrack2D {
    pub joint_id: JointId,
    pub joint_name: String,
    pub values: Vec<f64>,
}

/// Keyed painter's draw-order swap event at time `time`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawOrderEvent2D {
    pub time: f64,
    pub order: Vec<LinkId>,
}

/// Sampled 2D animation clip for a [`Rig2D`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Clip2D {
    pub name: String,
    pub duration: f64,
    pub fps: f64,
    pub looped: bool,
    #[serde(default)]
    pub is_physics_sim: bool,
    /// True when intentional stepped ("on-2s"/"on-3s") or hitstop holds were applied.
    #[serde(default)]
    pub is_stylized_stepped: bool,
    pub declared_speed_mps: Option<f64>,
    pub times: Vec<f64>,
    pub link_tracks: Vec<LinkTrack2D>,
    pub joint_tracks: Vec<JointTrack2D>,
    #[serde(default)]
    pub cloth_tracks: Vec<ClothTrack2D>,
    pub draw_order_events: Vec<DrawOrderEvent2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub events: Vec<AnimEvent>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hitboxes: Vec<HitboxWindow2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub slot_swaps: Vec<SlotSwap2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub smear_arcs: Vec<SmearArc2D>,
    #[serde(default)]
    pub root_motion_mode: RootMotionMode,
    /// Additional clips bundled via `pack_clips([...])` for multi-clip engine export.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub packed_clips: Vec<Clip2D>,
    /// Optional declarative animation state machine graph for game-engine export.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub state_machine: Option<StateMachineSpec>,
    /// Optional procedural facial blink & lip-sync track.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub facial: Option<FacialTrack>,
    pub max_loop_residual_m: f64,
    pub peak_joint_torques: Vec<(String, f64)>,
}

impl Clip2D {
    #[must_use]
    pub fn new(name: impl Into<String>, duration: f64, fps: f64, looped: bool) -> Self {
        let fps = fps.max(1.0);
        let duration = duration.max(1.0 / fps);
        let num_frames = ((duration * fps).round() as usize).max(2) + 1;
        let dt = duration / ((num_frames - 1) as f64);
        let times = (0..num_frames).map(|i| i as f64 * dt).collect();
        Self {
            name: name.into(),
            duration,
            fps,
            looped,
            is_physics_sim: false,
            is_stylized_stepped: false,
            declared_speed_mps: None,
            times,
            link_tracks: Vec::new(),
            joint_tracks: Vec::new(),
            cloth_tracks: Vec::new(),
            draw_order_events: Vec::new(),
            events: Vec::new(),
            hitboxes: Vec::new(),
            slot_swaps: Vec::new(),
            smear_arcs: Vec::new(),
            root_motion_mode: RootMotionMode::None,
            packed_clips: Vec::new(),
            state_machine: None,
            facial: None,
            max_loop_residual_m: 0.0,
            peak_joint_torques: Vec::new(),
        }
    }

    #[must_use]
    pub fn num_frames(&self) -> usize {
        self.times.len()
    }

    /// Return this clip plus any additional clips bundled via `pack_clips([...])`.
    #[must_use]
    pub fn all_clips(&self) -> Vec<&Clip2D> {
        let mut out = Vec::with_capacity(1 + self.packed_clips.len());
        out.push(self);
        for c in &self.packed_clips {
            out.push(c);
        }
        out
    }

    #[must_use]
    pub fn sample_link_pose(&self, link_id: LinkId, t: f64) -> Option<Transform2D> {
        let track = self.link_tracks.iter().find(|tr| tr.link_id == link_id)?;
        if self.times.is_empty() || track.positions.is_empty() {
            return None;
        }
        if t <= self.times[0] || self.times.len() == 1 {
            return Some(Transform2D {
                pos: track.positions[0],
                rot: Rot2::from_angle(track.angles[0]),
                scale: track.scales[0],
                shear: track.shears[0],
            });
        }
        let last = self.times.len() - 1;
        if t >= self.times[last] {
            return Some(Transform2D {
                pos: track.positions[last],
                rot: Rot2::from_angle(track.angles[last]),
                scale: track.scales[last],
                shear: track.shears[last],
            });
        }
        let idx = self
            .times
            .partition_point(|&tk| tk <= t)
            .saturating_sub(1)
            .min(last - 1);
        let t0 = self.times[idx];
        let t1 = self.times[idx + 1];
        let alpha = if (t1 - t0).abs() > 1e-12 {
            ((t - t0) / (t1 - t0)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let angle = track.angles[idx] + (track.angles[idx + 1] - track.angles[idx]) * alpha;
        Some(Transform2D {
            pos: track.positions[idx].lerp(track.positions[idx + 1], alpha),
            rot: Rot2::from_angle(angle),
            scale: track.scales[idx].lerp(track.scales[idx + 1], alpha),
            shear: track.shears[idx].lerp(track.shears[idx + 1], alpha),
        })
    }

    #[must_use]
    pub fn sample_all_links(&self, rig: &Rig2D, t: f64) -> Vec<Transform2D> {
        rig.links
            .iter()
            .map(|l| self.sample_link_pose(l.id, t).unwrap_or(l.rest_world))
            .collect()
    }

    /// Sample linearly interpolated 2D cloth vertex positions for `garment_name` at time `t`.
    #[must_use]
    pub fn sample_cloth_positions(&self, garment_name: &str, t: f64) -> Option<Vec<Vec2>> {
        let ct = self
            .cloth_tracks
            .iter()
            .find(|c| c.garment_name == garment_name)?;
        if self.times.is_empty() || ct.frames.is_empty() {
            return None;
        }
        if t <= self.times[0] || ct.frames.len() == 1 {
            return Some(ct.frames[0].clone());
        }
        let last = self.times.len().min(ct.frames.len()) - 1;
        if t >= self.times[last] {
            return Some(ct.frames[last].clone());
        }
        let idx = self
            .times
            .partition_point(|&tk| tk <= t)
            .saturating_sub(1)
            .min(last - 1);
        let t0 = self.times[idx];
        let t1 = self.times[idx + 1];
        let alpha = if (t1 - t0).abs() > 1e-12 {
            ((t - t0) / (t1 - t0)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        Some(
            ct.frames[idx]
                .iter()
                .zip(ct.frames[idx + 1].iter())
                .map(|(&a, &b)| a.lerp(b, alpha))
                .collect(),
        )
    }

    /// Active draw order at time `t` (falls back to rig static `z_order`).
    #[must_use]
    pub fn draw_order_at(&self, rig: &Rig2D, t: f64) -> Vec<LinkId> {
        let mut active: Option<&[LinkId]> = None;
        for ev in &self.draw_order_events {
            if ev.time <= t + 1e-9 {
                active = Some(&ev.order);
            }
        }
        match active {
            Some(order) if !order.is_empty() => order.to_vec(),
            _ => rig.draw_order_links(),
        }
    }

    #[must_use]
    pub fn swept_world_aabb(&self, rig: &Rig2D) -> Aabb2 {
        let mut total = Aabb2::EMPTY;
        for link in &rig.links {
            let mut local_bb = link.mesh.as_ref().map(|m| m.aabb()).unwrap_or(Aabb2::EMPTY);
            for col in &link.colliders {
                local_bb = local_bb.union(&col.local_aabb());
            }
            if let Some(len) = link.bone_length {
                local_bb = local_bb.union(&Aabb2 {
                    min: Vec2::new(-0.02, -0.02),
                    max: Vec2::new(len + 0.02, 0.02),
                });
            }
            if local_bb.is_empty() {
                local_bb = Aabb2::from_point(Vec2::ZERO).expand_scalar(0.05);
            }
            if let Some(track) = self.link_tracks.iter().find(|tr| tr.link_id == link.id) {
                for i in 0..track.positions.len() {
                    let tf = Transform2D {
                        pos: track.positions[i],
                        rot: Rot2::from_angle(track.angles[i]),
                        scale: track.scales[i],
                        shear: track.shears[i],
                    };
                    total = total.union(&local_bb.transformed(&tf));
                }
            } else {
                total = total.union(&local_bb.transformed(&link.rest_world));
            }
        }
        for sm in &rig.skinned_meshes {
            let mesh_bb = sm.mesh.aabb().transformed(&sm.rest_world);
            total = total.union(&mesh_bb);
            if let Some(root_tr) = self.link_tracks.iter().find(|tr| tr.link_id == rig.root) {
                let root_rest = rig.links[rig.root.0].rest_world.pos;
                for &p in &root_tr.positions {
                    let shift = p - root_rest;
                    total = total.union(&Aabb2 {
                        min: mesh_bb.min + shift,
                        max: mesh_bb.max + shift,
                    });
                }
            }
        }
        for ct in &self.cloth_tracks {
            for frame in &ct.frames {
                for &p in frame {
                    total = total.union(&Aabb2::from_point(p));
                }
            }
        }
        for c in &rig.cloths {
            total = total.union(&c.aabb());
        }
        if total.is_empty() {
            Aabb2 { min: Vec2::splat(-0.5), max: Vec2::splat(0.5) }
        } else {
            total
        }
    }
}
