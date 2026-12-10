use bonedry_bind::compute_polyhedral_inertia;
use bonedry_core::{Axis, Mat3, Quat, Transform, TriMesh, Vec3};

#[test]
fn exact_inertia_off_origin_box() {
    let (a, b, c) = (0.4, 0.25, 0.12);
    let density = 2700.0; // Al 6061 kg/m^3
    let offset = Vec3::new(1000.0, -500.0, 250.0);

    let mesh = TriMesh::make_box("off_box", a, b, c).transformed(&Transform::from_pos(offset));
    let mp = compute_polyhedral_inertia(&mesh, density);

    assert!(mp.watertight);
    assert!(!mp.winding_inverted);

    let expected_vol = a * b * c;
    let expected_mass = density * expected_vol;
    assert!((mp.volume - expected_vol).abs() / expected_vol < 1e-12);
    assert!((mp.mass - expected_mass).abs() / expected_mass < 1e-12);
    assert!((mp.com_local - offset).length() < 1e-9);

    let ix = (expected_mass / 12.0) * (b * b + c * c);
    let iy = (expected_mass / 12.0) * (a * a + c * c);
    let iz = (expected_mass / 12.0) * (a * a + b * b);

    assert!((mp.inertia_com.get(0, 0) - ix).abs() / ix < 1e-9);
    assert!((mp.inertia_com.get(1, 1) - iy).abs() / iy < 1e-9);
    assert!((mp.inertia_com.get(2, 2) - iz).abs() / iz < 1e-9);
    assert!(mp.inertia_com.get(0, 1).abs() < 1e-11);
    assert!(mp.inertia_com.get(0, 2).abs() < 1e-11);
    assert!(mp.inertia_com.get(1, 2).abs() < 1e-11);
}

#[test]
fn exact_inertia_rotated_cylinder_jacobi() {
    let r = 0.15;
    let h = 0.80;
    let density = 7850.0;
    let rot = Quat::from_axis_angle(Vec3::new(1.0, -2.0, 0.7), 1.15);
    let shift = Vec3::new(3.2, -1.7, 5.4);

    let mesh = TriMesh::make_cylinder("cyl", r, h, 160, Axis::Z)
        .transformed(&Transform::from_pos_rot(shift, rot));
    let mp = compute_polyhedral_inertia(&mesh, density);

    assert!(mp.watertight);
    assert!((mp.com_local - shift).length() < 1e-9);

    // Analytic solid cylinder moments (exact for N->inf, within 0.2% at 160 segs)
    let i_axial = 0.5 * mp.mass * r * r;
    let i_radial = (mp.mass / 12.0) * (3.0 * r * r + h * h);

    let mut principal = mp.diag_inertia.to_array();
    principal.sort_by(|a, b| a.total_cmp(b));

    assert!((principal[0] - i_axial).abs() / i_axial < 2e-3);
    assert!((principal[1] - i_radial).abs() / i_radial < 2e-3);
    assert!((principal[2] - i_radial).abs() / i_radial < 2e-3);

    // Verify R * diag(I) * R^T == inertia_com and det(R) == +1
    let r_mat = mp.principal_quat.to_mat3();
    assert!((r_mat.det() - 1.0).abs() < 1e-12);
    let recon = r_mat
        .mul_mat3(&Mat3::from_diagonal(mp.diag_inertia))
        .mul_mat3(&r_mat.transpose());
    for row in 0..3 {
        for col in 0..3 {
            assert!((recon.get(row, col) - mp.inertia_com.get(row, col)).abs() < 1e-10);
        }
    }
}
