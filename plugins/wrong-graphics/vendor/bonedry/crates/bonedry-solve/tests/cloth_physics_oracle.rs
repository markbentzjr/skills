use bonedry_bind::{build_biped_2d, build_standard_biped_rig, GvbConfig};
use bonedry_core::{Clip, Clip2D, ClothGarment3D, ClothMaterial, Vec2, Vec3};
use bonedry_solve::{simulate_cloth_2d, simulate_cloth_3d, ClothSim2DConfig, ClothSim3DConfig};

#[test]
fn cloth_3d_xpbd_gravity_wind_inextensibility_and_loop_closure() {
    let mut rig = build_standard_biped_rig("hero_3d", &GvbConfig::default()).unwrap();
    let chest = rig.link_id("chest").unwrap();
    let cape = ClothGarment3D::make_cape_3d(
        "cape",
        chest,
        rig.links[chest.0].rest_world,
        Vec3::new(-0.10, 0.0, 1.44),
        0.38,
        0.64,
        0.92,
        6,
        8,
        [0.78, 0.16, 0.18, 1.0],
        ClothMaterial::cape(),
    );
    let rest_edge_01 = cape.rest_positions[0].distance(cape.rest_positions[6]);
    rig.cloths.push(cape);

    let mut clip = Clip::new("stand_wind", 1.0, 20.0, true);
    let cfg = ClothSim3DConfig {
        wind: Vec3::new(-3.0, 0.3, 0.0),
        gust_amp: 0.5,
        substeps: 8,
        iterations: 8,
        collide_body: true,
        ..ClothSim3DConfig::default()
    };
    simulate_cloth_3d(&rig, &mut clip, &cfg);

    assert_eq!(clip.cloth_tracks.len(), 1);
    let tr = &clip.cloth_tracks[0];
    assert_eq!(tr.frames.len(), clip.num_frames());

    // 1. Pinned top vertex stays locked to chest shoulder
    let p0_rest = rig.cloths[0].rest_positions[0];
    for frame in &tr.frames {
        assert!(frame[0].distance(p0_rest) < 1e-4, "pinned vertex drifted");
    }

    // 2. Strong -X wind pushes bottom hem further back (-X) than rest pose
    let last_idx = rig.cloths[0].rest_positions.len() - 1;
    let hem_rest_x = rig.cloths[0].rest_positions[last_idx].x;
    let hem_mid_x = tr.frames[tr.frames.len() / 2][last_idx].x;
    assert!(
        hem_mid_x < hem_rest_x - 0.08,
        "3D cloth hem should billow backward under -X wind: rest={hem_rest_x:.3}, sim={hem_mid_x:.3}"
    );

    // 3. Stretch inextensibility: structural edge length stays within 6% of rest
    let sim_edge_01 = tr.frames[tr.frames.len() / 2][0].distance(tr.frames[tr.frames.len() / 2][6]);
    assert!(
        (sim_edge_01 - rest_edge_01).abs() / rest_edge_01 < 0.06,
        "3D cloth over-stretched: rest={rest_edge_01:.4}, sim={sim_edge_01:.4}"
    );

    // 4. Seamless periodic loop closure
    let max_seam = tr
        .frames
        .first()
        .unwrap()
        .iter()
        .zip(tr.frames.last().unwrap().iter())
        .map(|(&a, &b)| a.distance(b))
        .fold(0.0f64, f64::max);
    assert!(max_seam < 1e-5, "3D looped cloth seam mismatch: {max_seam}");
}

#[test]
fn cloth_2d_xpbd_flared_cloak_wind_area_and_loop_closure() {
    let rig = build_biped_2d("hero_2d", "side");
    assert_eq!(rig.cloths.len(), 1, "biped_2d should carry flared 2D XPBD cloak");
    assert!(
        rig.link_id("cape_1").is_none(),
        "legacy skinny cape_1 stick must be replaced by real 2D cloth"
    );

    let mut clip = Clip2D::new("wind_2d", 1.0, 20.0, true);
    clip.declared_speed_mps = Some(1.4);
    simulate_cloth_2d(
        &rig,
        &mut clip,
        &ClothSim2DConfig {
            wind: Vec2::new(-1.5, 0.0),
            gust_amp: 0.6,
            substeps: 8,
            iterations: 8,
            collide_body: true,
            ..ClothSim2DConfig::default()
        },
    );

    assert_eq!(clip.cloth_tracks.len(), 1);
    let tr = &clip.cloth_tracks[0];
    let n_verts = rig.cloths[0].rest_positions.len();

    // Bottom hem streams backward (-X) relative to collar under walk slipstream + wind
    let mid = &tr.frames[tr.frames.len() / 2];
    let collar_x = mid[0].x;
    let hem_x = mid[n_verts - 1].x;
    assert!(
        hem_x < collar_x - 0.12,
        "2D cloth hem should billow behind collar: collar={collar_x:.3}, hem={hem_x:.3}"
    );

    // Flared cloth maintains non-collapsed hem width (no collapse into a skinny line)
    let cols = 4usize;
    let hem_left = mid[n_verts - cols];
    let hem_right = mid[n_verts - 1];
    let hem_width = hem_left.distance(hem_right);
    assert!(
        hem_width > 0.14,
        "2D flared cloth should maintain wide hem silhouette, got {hem_width:.3} m"
    );

    // Seamless periodic loop closure
    let max_seam = tr
        .frames
        .first()
        .unwrap()
        .iter()
        .zip(tr.frames.last().unwrap().iter())
        .map(|(&a, &b)| a.distance(b))
        .fold(0.0f64, f64::max);
    assert!(max_seam < 1e-5, "2D looped cloth seam mismatch: {max_seam}");
}
