//! Gamedev Animation & Rigging IR: Attachment Sockets, Gameplay Events, Hitbox/Hurtbox/I-Frame
//! Windows, 2D Slot Swaps, Weapon Smear Arcs, and Root Motion modes.

use crate::d2::math::Vec2;
use crate::d2::Mesh2D;
use crate::math::{Quat, Vec3};
use crate::mesh::TriMesh;
use crate::rig::LinkId;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// Attachment socket on a 3D [`crate::RigGraph`] (UE5 Socket / Godot BoneAttachment3D / Unity Transform).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Socket3D {
    pub name: String,
    pub parent: LinkId,
    pub local_offset: Vec3,
    pub local_rot: Quat,
    pub scale: Vec3,
}

/// Attachment socket on a 2D [`crate::Rig2D`] (Spine slot / Godot Marker2D / Unity Transform).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Socket2D {
    pub name: String,
    pub parent: LinkId,
    pub local_offset: Vec2,
    /// Local CCW orientation offset in radians.
    pub local_angle: f64,
    pub scale: Vec2,
}

/// Frame-accurate gameplay cue event (footstep SFX, VFX spawn, weapon trail, cancel window).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AnimEvent {
    pub time: f64,
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<String>,
}

/// Gameplay collision window kind for combat animations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum HitboxKind {
    #[default]
    Hitbox,
    Hurtbox,
    IFrame,
}

/// Active 3D combat hitbox / hurtbox / i-frame window bound to a rig bone.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HitboxWindow3D {
    pub name: String,
    pub bone: LinkId,
    pub start_time: f64,
    pub end_time: f64,
    pub local_offset: Vec3,
    pub radius: f64,
    pub damage: f64,
    pub kind: HitboxKind,
}

/// Active 2D combat hitbox / hurtbox / i-frame window bound to a 2D rig bone.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HitboxWindow2D {
    pub name: String,
    pub bone: LinkId,
    pub start_time: f64,
    pub end_time: f64,
    pub local_offset: Vec2,
    pub radius: f64,
    pub damage: f64,
    pub kind: HitboxKind,
}

/// Keyed 2D slot attachment swap (eye blink, fist/open hand, facial expression, weapon swap).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SlotSwap2D {
    pub time: f64,
    pub slot: String,
    pub attachment: String,
}

/// Procedural weapon/limb motion-smear ribbon swept across `[start_time, end_time]` in 2D.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmearArc2D {
    pub name: String,
    pub bone: LinkId,
    pub start_time: f64,
    pub end_time: f64,
    pub base_local: Vec2,
    pub tip_local: Vec2,
    pub color: [f32; 4],
}

/// Procedural weapon/limb motion-smear ribbon swept across `[start_time, end_time]` in 3D.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmearArc3D {
    pub name: String,
    pub bone: LinkId,
    pub start_time: f64,
    pub end_time: f64,
    pub base_local: Vec3,
    pub tip_local: Vec3,
    pub color: [f32; 4],
}

/// Root-motion baking strategy for game character controllers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RootMotionMode {
    #[default]
    None,
    /// Zero horizontal root drift while preserving vertical bounce/bob.
    InPlace,
    /// Bake world-space travel displacement (`declared_speed_mps`) cleanly onto the root track.
    Extract,
}

/// Visual/physical weapon or prop mesh mounted directly on a 3D [`Socket3D`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EquippedProp3D {
    pub name: String,
    pub socket_name: String,
    pub parent: LinkId,
    pub local_offset: Vec3,
    pub local_rot: Quat,
    #[serde(skip)]
    pub mesh: Arc<TriMesh>,
    /// Blade/barrel base in prop-local space (used to derive smear ribbons & hitboxes).
    pub base_local: Vec3,
    /// Blade/barrel tip in prop-local space (used to derive smear ribbons & hitboxes).
    pub tip_local: Vec3,
    /// Optional off-hand grip point in prop-local space (used by `two_hand_grip` IK).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offhand_grip_local: Option<Vec3>,
}

/// Visual/physical weapon or prop mesh mounted directly on a 2D [`Socket2D`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EquippedProp2D {
    pub name: String,
    pub socket_name: String,
    pub parent: LinkId,
    pub local_offset: Vec2,
    pub local_angle: f64,
    #[serde(skip)]
    pub mesh: Arc<Mesh2D>,
    pub base_local: Vec2,
    pub tip_local: Vec2,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offhand_grip_local: Option<Vec2>,
    pub z_order: i32,
}

/// Declarative animation state node for game-engine state machines (Godot `AnimationTree`, Unity Animator, UE5 StateMachine).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StateNodeSpec {
    pub name: String,
    pub clip_name: String,
    pub looped: bool,
    pub position: [f32; 2],
}

/// Declarative transition between two animation states.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StateTransitionSpec {
    pub from: String,
    pub to: String,
    pub blend_s: f64,
    pub condition: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exit_time: Option<f64>,
}

/// Declarative animation state machine graph attached to a multi-clip character pack.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StateMachineSpec {
    pub name: String,
    pub entry_state: String,
    pub states: Vec<StateNodeSpec>,
    pub transitions: Vec<StateTransitionSpec>,
}

/// Per-frame procedural facial animation track (blinks, jaw/viseme lip-sync, expression).
/// Exported as glTF 2.0 morph targets (`blink`, `jaw_open`, `smile`) in 3D and `SlotSwap2D` + live face overlays in 2D.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FacialTrack {
    /// Per-frame eye-blink closure weight in `[0.0, 1.0]`.
    pub blink_weights: Vec<f32>,
    /// Per-frame jaw / mouth open weight in `[0.0, 1.0]` driven by `lip_sync`.
    pub jaw_open: Vec<f32>,
    /// Per-frame mouth stretch / smile weight in `[0.0, 1.0]`.
    pub mouth_smile: Vec<f32>,
    /// Per-frame discrete viseme label (`"rest"`, `"A"`, `"E"`, `"I"`, `"O"`, `"U"`, `"M"`, `"F"`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub visemes: Vec<String>,
}
