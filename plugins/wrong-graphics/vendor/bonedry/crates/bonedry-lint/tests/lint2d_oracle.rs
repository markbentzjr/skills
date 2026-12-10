use bonedry_bind::{bind_rigid_2d, PartInput2D};
use bonedry_core::{Clip2D, LinkId, LinkTrack2D, Mesh2D, Shape2D, Transform2D, Vec2};
use bonedry_lint::{check_swept_collisions_2d, lint_rig_and_clip_2d, LintConfig};
use std::sync::Arc;

#[test]
fn swept_ccd_2d_catches_mid_frame_tunneling_and_clean_clip_is_zero_token() {
    let wall = PartInput2D {
        name: "wall".into(),
        mesh: Some(Arc::new(Mesh2D::make_rect("wall", 0.04, 0.50))),
        colliders: vec![Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.02, 0.25) }],
        rest_world: Transform2D::from_pos(Vec2::new(0.0, 0.0)),
        z_order: 0,
        is_static: true,
        restitution: 0.0,
        friction: 0.5,
        density: None,
        tags: Vec::new(),
    };
    let bullet = PartInput2D {
        name: "bullet".into(),
        mesh: Some(Arc::new(Mesh2D::make_circle("bullet", 0.03, 16))),
        colliders: vec![Shape2D::Circle { center: Vec2::ZERO, radius: 0.03 }],
        rest_world: Transform2D::from_pos(Vec2::new(-0.30, 0.0)),
        z_order: 1,
        is_static: false,
        restitution: 0.0,
        friction: 0.5,
        density: None,
        tags: Vec::new(),
    };
    let rig = bind_rigid_2d("tunnel_test", Some("wall"), &[wall, bullet], 100.0, Vec2::ZERO, None, 100.0).unwrap();

    // Frame 0: bullet at x=-0.30 (clear), Frame 1: bullet at x=+0.30 (clear) -> tunnels straight through wall at x=0!
    let mut tunnel_clip = Clip2D::new("tunnel", 0.5, 2.0, false);
    tunnel_clip.times = vec![0.0, 0.5];
    tunnel_clip.link_tracks = vec![
        LinkTrack2D {
            link_id: LinkId(0),
            link_name: "wall".into(),
            positions: vec![Vec2::ZERO, Vec2::ZERO],
            angles: vec![0.0, 0.0],
            scales: vec![Vec2::ONE, Vec2::ONE],
            shears: vec![Vec2::ZERO, Vec2::ZERO],
        },
        LinkTrack2D {
            link_id: LinkId(1),
            link_name: "bullet".into(),
            positions: vec![Vec2::new(-0.30, 0.0), Vec2::new(0.30, 0.0)],
            angles: vec![0.0, 0.0],
            scales: vec![Vec2::ONE, Vec2::ONE],
            shears: vec![Vec2::ZERO, Vec2::ZERO],
        },
    ];

    let rep = check_swept_collisions_2d(&rig, &tunnel_clip, 1e-4);
    assert!(rep.has_errors(), "2D RCA swept CCD must catch mid-frame tunneling!");
    assert_eq!(rep.collisions.len(), 1);
    assert!((rep.collisions[0].toi - 0.25).abs() < 0.08, "TOI should be near 0.25s, got {}", rep.collisions[0].toi);

    // Clean clip moving parallel to wall (y = +0.50 -> never hits) must emit 0 tokens
    let mut clean_clip = Clip2D::new("clean", 0.5, 2.0, false);
    clean_clip.times = vec![0.0, 0.5];
    clean_clip.link_tracks = vec![
        tunnel_clip.link_tracks[0].clone(),
        LinkTrack2D {
            link_id: LinkId(1),
            link_name: "bullet".into(),
            positions: vec![Vec2::new(-0.30, 0.50), Vec2::new(0.30, 0.50)],
            angles: vec![0.0, 0.0],
            scales: vec![Vec2::ONE, Vec2::ONE],
            shears: vec![Vec2::ZERO, Vec2::ZERO],
        },
    ];
    let clean_rep = lint_rig_and_clip_2d(&rig, Some(&clean_clip), &LintConfig::default(), &[]);
    assert!(clean_rep.is_clean(), "Clean 2D clip should produce 0 tokens, got: {}", clean_rep.format_compact());
    assert!(clean_rep.format_compact().is_empty());
}
