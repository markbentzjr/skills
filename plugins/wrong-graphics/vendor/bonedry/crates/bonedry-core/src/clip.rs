use crate::cloth::{ClothTrack3D, GroomTrack3D};
use crate::gamedev::{
    AnimEvent, FacialTrack, HitboxWindow3D, RootMotionMode, SmearArc3D, StateMachineSpec,
};
use crate::math::{Aabb, Quat, Transform, Vec3};
use crate::rig::{JointId, LinkId, RigGraph};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LinkTrack {
    pub link_id: LinkId,
    pub link_name: String,
    pub positions: Vec<Vec3>,
    pub rotations: Vec<Quat>,
    pub scales: Vec<Vec3>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointTrack {
    pub joint_id: JointId,
    pub joint_name: String,
    pub values: Vec<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Clip {
    pub name: String,
    pub duration: f64,
    pub fps: f64,
    pub looped: bool,
    pub declared_speed_mps: Option<f64>,
    pub times: Vec<f64>,
    pub link_tracks: Vec<LinkTrack>,
    pub joint_tracks: Vec<JointTrack>,
    #[serde(default)]
    pub cloth_tracks: Vec<ClothTrack3D>,
    /// Sampled per-frame guide-interpolated 3D groom curve CVs (`UsdGeomBasisCurves`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub groom_tracks: Vec<GroomTrack3D>,
    /// True when intentional stepped ("on-2s"/"on-3s") or hitstop holds were applied.
    #[serde(default)]
    pub is_stylized_stepped: bool,
    /// Optional VFX motion-blur shutter sampling `(subframes, shutter_open, shutter_close)`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shutter: Option<(usize, f64, f64)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub events: Vec<AnimEvent>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hitboxes: Vec<HitboxWindow3D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub smear_arcs: Vec<SmearArc3D>,
    #[serde(default)]
    pub root_motion_mode: RootMotionMode,
    /// Additional clips bundled via `pack_clips([...])` for multi-clip engine export.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub packed_clips: Vec<Clip>,
    /// Optional declarative animation state machine graph for game-engine export.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub state_machine: Option<StateMachineSpec>,
    /// Optional procedural facial blink & lip-sync track (glTF morph targets).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub facial: Option<FacialTrack>,
    pub max_loop_residual_m: f64,
    pub peak_joint_torques: Vec<(String, f64)>,
}

impl Clip {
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
            declared_speed_mps: None,
            times,
            link_tracks: Vec::new(),
            joint_tracks: Vec::new(),
            cloth_tracks: Vec::new(),
            groom_tracks: Vec::new(),
            is_stylized_stepped: false,
            shutter: None,
            events: Vec::new(),
            hitboxes: Vec::new(),
            smear_arcs: Vec::new(),
            root_motion_mode: RootMotionMode::None,
            packed_clips: Vec::new(),
            state_machine: None,
            facial: None,
            max_loop_residual_m: 0.0,
            peak_joint_torques: Vec::new(),
        }
    }

    pub fn num_frames(&self) -> usize {
        self.times.len()
    }

    /// Return this clip plus any additional clips bundled via `pack_clips([...])`.
    pub fn all_clips(&self) -> Vec<&Clip> {
        let mut out = Vec::with_capacity(1 + self.packed_clips.len());
        out.push(self);
        for c in &self.packed_clips {
            out.push(c);
        }
        out
    }

    pub fn sample_link_pose(&self, link_id: LinkId, t: f64) -> Option<Transform> {
        let track = self.link_tracks.iter().find(|tr| tr.link_id == link_id)?;
        if self.times.is_empty() || track.positions.is_empty() {
            return None;
        }
        if t <= self.times[0] || self.times.len() == 1 {
            return Some(Transform {
                pos: track.positions[0],
                rot: track.rotations[0],
                scale: track.scales[0],
            });
        }
        let last = self.times.len() - 1;
        if t >= self.times[last] {
            return Some(Transform {
                pos: track.positions[last],
                rot: track.rotations[last],
                scale: track.scales[last],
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
        Some(Transform {
            pos: track.positions[idx].lerp(track.positions[idx + 1], alpha),
            rot: track.rotations[idx].slerp(track.rotations[idx + 1], alpha),
            scale: track.scales[idx].lerp(track.scales[idx + 1], alpha),
        })
    }

    pub fn sample_all_links(&self, rig: &RigGraph, t: f64) -> Vec<Transform> {
        rig.links
            .iter()
            .map(|l| self.sample_link_pose(l.id, t).unwrap_or(l.rest_world))
            .collect()
    }

    /// Sample linearly interpolated 3D cloth vertex positions for `garment_name` at time `t`.
    pub fn sample_cloth_positions(&self, garment_name: &str, t: f64) -> Option<Vec<Vec3>> {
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

    pub fn swept_world_aabb(&self, rig: &RigGraph) -> Aabb {
        let mut total = Aabb::EMPTY;
        for link in &rig.links {
            let local_bb = link
                .mesh
                .as_ref()
                .map(|m| m.aabb())
                .unwrap_or_else(|| Aabb::from_point(Vec3::ZERO).expand_scalar(0.05));
            if let Some(track) = self.link_tracks.iter().find(|tr| tr.link_id == link.id) {
                for i in 0..track.positions.len() {
                    let tf = Transform {
                        pos: track.positions[i],
                        rot: track.rotations[i],
                        scale: track.scales[i],
                    };
                    total = total.union(&local_bb.transformed(&tf));
                }
            } else {
                total = total.union(&local_bb.transformed(&link.rest_world));
            }
        }
        // Include skinned meshes expanded over root/bone trajectories
        for sm in &rig.skinned_meshes {
            let mesh_bb = sm.mesh.aabb().transformed(&sm.rest_world);
            total = total.union(&mesh_bb);
            if let Some(root_tr) = self.link_tracks.iter().find(|tr| tr.link_id == rig.root) {
                let root_rest = rig.links[rig.root.0].rest_world.pos;
                for &p in &root_tr.positions {
                    let shift = p - root_rest;
                    total = total.union(&Aabb { min: mesh_bb.min + shift, max: mesh_bb.max + shift });
                }
            }
        }
        for ct in &self.cloth_tracks {
            for frame in &ct.frames {
                for &p in frame {
                    total = total.union(&Aabb::from_point(p));
                }
            }
        }
        for c in &rig.cloths {
            total = total.union(&c.aabb());
        }
        for g in &rig.grooms {
            total = total.union(&g.aabb());
        }
        for gt in &self.groom_tracks {
            for frame in &gt.frames {
                for &p in frame {
                    total = total.union(&Aabb::from_point(p));
                }
            }
        }
        if total.is_empty() {
            Aabb { min: Vec3::splat(-0.5), max: Vec3::splat(0.5) }
        } else {
            total
        }
    }
}
