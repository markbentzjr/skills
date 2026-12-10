use bonedry_bind::{
    bind_skin_2d, combine_mass_props_2d, compute_mesh2d_inertia, compute_polygon_inertia,
    compute_shape2d_inertia, decompose_convex_2d, deform_skinned_mesh_2d, Skin2DConfig,
    Skin2DMethod,
};
use bonedry_core::{DeformMode2D, Mesh2D, Rig2D, Rot2, Shape2D, Transform2D, Vec2};
use std::f64::consts::PI;
use std::sync::Arc;

#[test]
fn inertia_2d_matches_analytic_box_circle_and_l_shape() {
    let rho = 250.0;

    // 1. Rectangle (w=0.6, h=0.4)
    let rect_mesh = Mesh2D::make_rect("r", 0.6, 0.4);
    let m_poly = compute_polygon_inertia(&rect_mesh.outline, rho);
    let m_mesh = compute_mesh2d_inertia(&rect_mesh, rho);
    let expected_area = 0.6 * 0.4;
    let expected_mass = expected_area * rho;
    let expected_iz = expected_mass * (0.6 * 0.6 + 0.4 * 0.4) / 12.0;

    assert!((m_poly.area - expected_area).abs() < 1e-12);
    assert!((m_poly.mass - expected_mass).abs() < 1e-11);
    assert!(m_poly.com_local.length() < 1e-12);
    assert!((m_poly.inertia_z - expected_iz).abs() < 1e-11);
    assert!((m_mesh.inertia_z - expected_iz).abs() < 1e-11);

    // 2. Circle (r=0.3)
    let circ = compute_shape2d_inertia(&Shape2D::Circle { center: Vec2::new(0.2, -0.1), radius: 0.3 }, rho);
    let c_mass = PI * 0.09 * rho;
    assert!((circ.mass - c_mass).abs() < 1e-12);
    assert!((circ.inertia_z - 0.5 * c_mass * 0.09).abs() < 1e-12);

    // 3. Concave L-shape decomposed into 2 boxes: [0,2]x[0,1] U [0,1]x[1,2]
    let l_pts = vec![
        Vec2::new(0.0, 0.0),
        Vec2::new(2.0, 0.0),
        Vec2::new(2.0, 1.0),
        Vec2::new(1.0, 1.0),
        Vec2::new(1.0, 2.0),
        Vec2::new(0.0, 2.0),
    ];
    let l_props = compute_polygon_inertia(&l_pts, rho);
    let b1 = compute_shape2d_inertia(&Shape2D::Rect { center: Vec2::new(1.0, 0.5), half_extents: Vec2::new(1.0, 0.5) }, rho);
    let b2 = compute_shape2d_inertia(&Shape2D::Rect { center: Vec2::new(0.5, 1.5), half_extents: Vec2::new(0.5, 0.5) }, rho);
    let combined = combine_mass_props_2d(&[b1, b2]);

    assert!((l_props.area - 3.0).abs() < 1e-12);
    assert!(l_props.com_local.distance(combined.com_local) < 1e-12);
    assert!((l_props.inertia_z - combined.inertia_z).abs() < 1e-10);

    // Convex decomposition of concave L-shape preserves exact area & yields strictly convex hulls
    let hulls = decompose_convex_2d(&l_pts);
    assert!(hulls.len() >= 2 && hulls.len() <= 4);
    let hull_area: f64 = hulls
        .iter()
        .map(|h| compute_shape2d_inertia(h, 1.0).area)
        .sum();
    assert!((hull_area - 3.0).abs() < 1e-10);
}

#[test]
fn skinning_2d_geodesic_and_harmonic_preserve_rest_and_weights() {
    // 2-bone bent arm inside a refined 2D polygon mesh
    let mut rig = Rig2D::new("arm");
    let b0 = rig.add_bone_world("upper", None, Vec2::new(0.0, 0.0), Vec2::new(0.5, 0.0), 0, None);
    let b1 = rig.add_bone_world("lower", Some(b0), Vec2::new(0.5, 0.0), Vec2::new(1.0, 0.0), 0, None);

    let outline = vec![
        Vec2::new(-0.05, -0.08),
        Vec2::new(1.05, -0.08),
        Vec2::new(1.05, 0.08),
        Vec2::new(-0.05, 0.08),
    ];
    let mesh = Arc::new(Mesh2D::make_polygon_refined("arm_skin", &outline, 0.07));
    assert!(mesh.positions.len() > 20);

    for (method, mode) in [
        (Skin2DMethod::Geodesic, DeformMode2D::Cor),
        (Skin2DMethod::Harmonic, DeformMode2D::DualComplex),
        (Skin2DMethod::Geodesic, DeformMode2D::Lbs),
    ] {
        let sm = bind_skin_2d(
            &rig,
            Arc::clone(&mesh),
            Transform2D::IDENTITY,
            &[b0, b1],
            &Skin2DConfig {
                resolution: 48,
                stiffness: 0.55,
                method,
                compute_cor: true,
                deform_mode: mode,
                z_order: 0,
            },
        )
        .expect("2D skin binding should succeed");

        for w in &sm.weights {
            let s: f32 = w.iter().sum();
            assert!((s - 1.0).abs() < 1e-4, "weights must sum to 1.0, got {s}");
        }

        // Rest pose identity
        let rest_poses: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
        let rest_deformed = deform_skinned_mesh_2d(&sm, &rest_poses);
        for (&orig, &def) in mesh.positions.iter().zip(rest_deformed.iter()) {
            assert!(orig.distance(def) < 1e-6, "rest deformation drifted by {}", orig.distance(def));
        }

        // 45-degree elbow bend stays finite and moves tip upward
        let mut bent = rest_poses.clone();
        bent[b1.0] = Transform2D::from_pos_rot(Vec2::new(0.5, 0.0), Rot2::from_angle(45.0_f64.to_radians()));
        let bent_verts = deform_skinned_mesh_2d(&sm, &bent);
        assert!(bent_verts.iter().all(|v| v.is_finite()));
        let max_y = bent_verts.iter().map(|v| v.y).fold(f64::NEG_INFINITY, f64::max);
        assert!(max_y > 0.25, "tip vertices should bend upward, got max_y={max_y}");
    }
}
