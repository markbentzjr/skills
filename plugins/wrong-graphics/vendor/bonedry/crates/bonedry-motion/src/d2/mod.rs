//! 2D Procedural Animation, Physics Rollouts, Locomotion, Squash-Stretch, Secondary Chains,
//! Holden Springs, Bollo Quintic Inertialization, and Generic 2D RL Policy Rollouts.

pub mod gamedev2d;
pub mod inertialize;
pub mod locomotion;
pub mod procedural;
pub mod rig_rl2d;
pub mod spring;
pub mod traversal2d;

pub use gamedev2d::{
    apply_additive_layer_2d, apply_look_at_2d, apply_root_motion_2d, apply_two_hand_grip_2d,
    generate_hit_react_2d, generate_idle_breathe_2d, generate_run_cycle_2d,
    generate_swing_attack_2d, mirror_clip_2d,
};
pub use traversal2d::{
    generate_crouch_walk_2d, generate_dodge_roll_2d, generate_jump_arc_2d,
    generate_quadruped_gait_2d, generate_strafe_pack_2d,
};

pub use inertialize::transition_inertial_quintic_2d;
pub use locomotion::{
    generate_jump_cycle_2d, generate_walk_cycle_2d, generate_wind_sway_2d, WalkCycle2DConfig,
};
pub use procedural::{
    apply_keyframes_2d, apply_secondary_chain_2d, apply_squash_stretch_2d, generate_actuate_2d,
    generate_ik_track_2d, generate_ik_track_multi_2d, generate_simulate_2d, ActuateTarget2D,
    IkTrack2DSpec, Keyframe2DSpec,
};
pub use rig_rl2d::{blend_rig2d_policy, rollout_rig2d_policy, RigRl2DEnv, RigRl2DSpec};
pub use spring::{
    smooth_clip_spring_2d, spring_decay_vec2, spring_follow_angle, spring_follow_vec2,
};
