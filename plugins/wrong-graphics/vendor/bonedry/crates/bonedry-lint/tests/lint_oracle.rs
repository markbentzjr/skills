use bonedry_bind::{bind_rigid_assembly, PartInput};
use bonedry_core::{Clip, LinkTrack, Quat, Transform, TriMesh, Vec3};
use bonedry_lint::{
    check_swept_collisions, lint_rig_and_clip, repair_quat_hemisphere, LintConfig,
};
use std::f64::consts::PI;
use std::sync::Arc;

#[test]
fn hygiene_catches_and_repairs_quat_flip_and_seam_jump() {
    let parts = vec![PartInput {
        name: "body".into(),
        mesh: Arc::new(TriMesh::make_box("body", 0.2, 0.2, 0.2)),
        rest_world: Transform::IDENTITY,
        tags: Vec::new(),
    }];
    let rig = bind_rigid_assembly("test", &parts, Some("body"), 2700.0).unwrap();

    let mut clip = Clip::new("bad_clip", 1.0, 30.0, true);
    let n = clip.num_frames();
    let mut positions = Vec::with_capacity(n);
    let mut rotations = Vec::with_capacity(n);
    for i in 0..n {
        let u = (i as f64) / ((n - 1) as f64);
        // Triangle wave (sharp velocity reversal at seam & midpoint spike)
        let x = if u < 0.5 { 0.4 * u } else { 0.4 * (1.0 - u) };
        positions.push(Vec3::new(x, 0.0, 0.0));
        let mut q = Quat::from_axis_angle(Vec3::Z, 0.5 * (2.0 * PI * u).sin());
        if i == 10 {
            q = q.neg_sign(); // Intentional hemisphere flip!
        }
        rotations.push(q);
    }
    clip.link_tracks.push(LinkTrack {
        link_id: rig.links[0].id,
        link_name: "body".into(),
        positions,
        rotations,
        scales: vec![Vec3::ONE; n],
    });

    let rep = lint_rig_and_clip(&rig, Some(&clip), &LintConfig::default(), &[]);
    assert!(rep.issues.iter().any(|i| i.code == "QUAT_HEMISPHERE_FLIP"));
    assert!(rep.issues.iter().any(|i| i.code == "LOOP_SEAM_VEL"));

    let fixed = repair_quat_hemisphere(&mut clip);
    assert!(fixed >= 1);
    let rep2 = lint_rig_and_clip(&rig, Some(&clip), &LintConfig::default(), &[]);
    assert!(!rep2.issues.iter().any(|i| i.code == "QUAT_HEMISPHERE_FLIP"));
}

#[test]
fn rotational_conservative_advancement_catches_midframe_tunneling_collision() {
    // Static post at (0.30, 0.0, 0.0), size 0.06 x 0.06 x 0.40.
    // Fast-swinging rigid arm (length 0.45 along +X, thickness 0.04) pivoted around Z at origin:
    // At t0 = 0.0: angle = -60 deg (completely clear of post!).
    // At t1 = 0.2: angle = +60 deg (completely clear of post!).
    // Naive keyframe-by-keyframe checks see ZERO overlap at t0 and t1.
    // Rotational Conservative Advancement MUST catch exact mid-frame swept collision at t ~ 0.1s!
    let arm_mesh = TriMesh::make_box("arm", 0.45, 0.04, 0.04)
        .transformed(&Transform::from_pos(Vec3::new(0.225, 0.0, 0.0)));
    let post_mesh = TriMesh::make_box("post", 0.06, 0.06, 0.40);

    let parts = vec![
        PartInput {
            name: "post".into(),
            mesh: Arc::new(post_mesh),
            rest_world: Transform::from_pos(Vec3::new(0.30, 0.0, 0.0)),
            tags: Vec::new(),
        },
        PartInput {
            name: "arm".into(),
            mesh: Arc::new(arm_mesh),
            rest_world: Transform::IDENTITY,
            tags: Vec::new(),
        },
    ];
    let rig = bind_rigid_assembly("tunnel_test", &parts, Some("post"), 2700.0).unwrap();

    // 2-frame clip: ONLY t0 and t1!
    let mut clip = Clip {
        name: "sweep_hit".into(),
        duration: 0.2,
        fps: 5.0,
        looped: false,
        declared_speed_mps: None,
        times: vec![0.0, 0.2],
        link_tracks: vec![
            LinkTrack {
                link_id: rig.link_id("post").unwrap(),
                link_name: "post".into(),
                positions: vec![Vec3::new(0.30, 0.0, 0.0); 2],
                rotations: vec![Quat::IDENTITY; 2],
                scales: vec![Vec3::ONE; 2],
            },
            LinkTrack {
                link_id: rig.link_id("arm").unwrap(),
                link_name: "arm".into(),
                positions: vec![Vec3::ZERO; 2],
                rotations: vec![
                    Quat::from_axis_angle(Vec3::Z, -60.0f64.to_radians()),
                    Quat::from_axis_angle(Vec3::Z, 60.0f64.to_radians()),
                ],
                scales: vec![Vec3::ONE; 2],
            },
        ],
        joint_tracks: Vec::new(),
        cloth_tracks: Vec::new(),
        groom_tracks: Vec::new(),
        is_stylized_stepped: false,
        shutter: None,
        events: Vec::new(),
        hitboxes: Vec::new(),
        smear_arcs: Vec::new(),
        root_motion_mode: bonedry_core::RootMotionMode::None,
        packed_clips: Vec::new(),
        state_machine: None,
        facial: None,
        max_loop_residual_m: 0.0,
        peak_joint_torques: Vec::new(),
    };

    let rep = check_swept_collisions(&rig, &clip, 1e-4);
    assert!(
        !rep.collisions.is_empty(),
        "Rotational CA failed to catch mid-frame swept collision!"
    );
    let hit = &rep.collisions[0];
    assert!(
        hit.toi > 0.05 && hit.toi < 0.15,
        "expected mid-frame TOI near 0.1s, got {:.4}s",
        hit.toi
    );

    // Now move post out of swing radius (x = 0.65): must report 0 collisions & 0 lint tokens!
    clip.link_tracks[0].positions = vec![Vec3::new(0.65, 0.0, 0.0); 2];
    let rep_clear = check_swept_collisions(&rig, &clip, 1e-4);
    assert!(rep_clear.is_clean(), "unexpected collision on clear swing");
    assert!(rep_clear.format_compact().is_empty());
}
