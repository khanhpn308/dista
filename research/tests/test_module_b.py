"""Comprehensive Stage 1 verification suite for Module B (VIO Frontend), AC-01..AC-10."""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import numpy as np
import pytest
from numpy.typing import NDArray

from dista_research.camera_model import (
    CameraModel,
    normalize_camera_timestamp_ns,
    scale_camera_intrinsics,
)
from dista_research.export_module_b_golden import (
    EXPECTED_DECIMAL_PLACES,
    build_module_b_golden_payload,
    canonicalize_expected_outputs,
)
from dista_research.imu_preintegration import (
    ImuPreintegrationResult,
    ImuPreintegrator,
    MergedImuSample,
    RawImuSample,
    evaluate_imu_residual_and_jacobians,
    merge_and_clip_imu_samples,
    needs_repropagation,
)
from dista_research.planar_homography import (
    compute_planar_homography,
    estimate_homography_dlt,
    estimate_homography_ransac,
    evaluate_visual_residual_and_jacobians,
)
from dista_research.so3 import (
    exp_s2,
    exp_so3,
    gravity_aligned_rotation,
    log_so3,
    nominal_r_bc,
    right_jacobian_inv_so3,
    right_jacobian_so3,
    s2_tangent_basis,
)
from dista_research.vio_config import (
    CameraIntrinsicsConfig,
    ImuNoiseConfig,
    InitializationConfig,
    KltConfig,
    PlaneSwitchConfig,
    PoseState,
    SonarScalePrior,
    StructureTensorConfig,
    VioFrontendConfig,
)
from dista_research.vio_frontend import (
    VioFrontend,
    calibrate_gyro_bias_moving,
    evaluate_plane_switch_model,
    initialize_imu_quasi_static,
    initialize_plane,
    load_module_d_session,
    should_create_keyframe,
)
from dista_research.vision_klt import (
    build_image_pyramid,
    compute_derotated_flow_and_expansion,
    compute_gradients,
    compute_structure_tensor,
    compute_visual_covariance,
    detect_features_shi_tomasi_grid,
    track_ic_klt_pyramid,
)

Float64Array = NDArray[np.float64]


def _make_rmx3461_cam_cfg() -> CameraIntrinsicsConfig:
    return CameraIntrinsicsConfig(
        output_width_px=640,
        output_height_px=480,
        pre_correction_active_array_size_px=(4000, 3000),
        lens_intrinsic_calibration=(2943.75, 2943.75, 2000.0, 1500.0, 0.0),
        lens_distortion=(0.0, 0.0, 0.0, 0.0, 0.0),
        sensor_orientation_deg=90,
        timestamp_source="REALTIME",
    )


def _synthetic_wall_texture(x: Float64Array, y: Float64Array) -> Float64Array:
    """Rich synthetic multi-frequency wall pattern in [15, 240] with crisp 2D gradients."""
    val = (
        128.0
        + 40.0 * np.sin(0.14 * x + 0.07 * y) * np.cos(0.11 * y - 0.05 * x)
        + 32.0 * np.sin(0.29 * x - 0.19 * y)
        + 28.0 * np.cos(0.25 * y + 0.13 * x)
        + 16.0 * np.sin(0.47 * x) * np.sin(0.43 * y)
    )
    return np.clip(val, 0.0, 255.0)


def _warp_image_homography(
    h_ji: Float64Array,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    w: int = 640,
    h: int = 480,
    ae_gain: float = 1.0,
    ae_offset: float = 0.0,
) -> NDArray[np.uint8]:
    """Render destination image j by inverse-warping source wall pattern via H_ji^{-1}."""
    h_ij = np.linalg.inv(h_ji)
    vv, uu = np.mgrid[0:h, 0:w].astype(np.float64)
    xj = (uu - cx) / fx
    yj = (vv - cy) / fy
    # Apply H_ij to [xj, yj, 1]
    wi = h_ij[2, 0] * xj + h_ij[2, 1] * yj + h_ij[2, 2]
    xi = (h_ij[0, 0] * xj + h_ij[0, 1] * yj + h_ij[0, 2]) / wi
    yi = (h_ij[1, 0] * xj + h_ij[1, 1] * yj + h_ij[1, 2]) / wi
    ui = fx * xi + cx
    vi = fy * yi + cy
    vals = np.clip(np.rint(ae_gain * _synthetic_wall_texture(ui, vi) + ae_offset), 0.0, 255.0)
    return vals.astype(np.uint8)


# ---------------------------------------------------------------------------
# AC-01: Camera2 intrinsics scaling, Brown-Conrady undistort, timestamps, R_bc
# ---------------------------------------------------------------------------


def test_camera_scaling_rmx3461_and_fallback_and_crop() -> None:
    cfg = _make_rmx3461_cam_cfg()
    s = scale_camera_intrinsics(cfg)
    assert math.isclose(s.fx_px, 471.0, abs_tol=1e-12)
    assert math.isclose(s.fy_px, 471.0, abs_tol=1e-12)
    assert math.isclose(s.cx_px, 320.0, abs_tol=1e-12)
    assert math.isclose(s.cy_px, 240.0, abs_tol=1e-12)
    assert math.isclose(s.skew_px, 0.0, abs_tol=1e-12)

    # Focal-length + physical sensor size fallback.
    cfg_fb = CameraIntrinsicsConfig(
        output_width_px=640,
        output_height_px=480,
        pre_correction_active_array_size_px=(4000, 3000),
        focal_length_mm=4.71,
        physical_size_mm=(6.4, 4.8),
    )
    s_fb = scale_camera_intrinsics(cfg_fb)
    assert math.isclose(s_fb.fx_px, 471.0, abs_tol=1e-9)
    assert math.isclose(s_fb.fy_px, 471.0, abs_tol=1e-9)
    assert math.isclose(s_fb.cx_px, 320.0, abs_tol=1e-9)
    assert math.isclose(s_fb.cy_px, 240.0, abs_tol=1e-9)

    # Aspect-ratio center crop: 16:9 crop (3840x2160) -> 4:3 output (640x480).
    cfg_crop = CameraIntrinsicsConfig(
        output_width_px=640,
        output_height_px=480,
        pre_correction_active_array_size_px=(4000, 3000),
        scaler_crop_region_px=(80, 420, 3840, 2160),
        lens_intrinsic_calibration=(3000.0, 3000.0, 2000.0, 1500.0, 10.0),
    )
    sc = scale_camera_intrinsics(cfg_crop)
    # Effective 4:3 width = 2160 * 4 / 3 = 2880 -> x_crop = 80 + (3840 - 2880)/2 = 560.
    assert sc.crop_region_px == pytest.approx((560.0, 420.0, 2880.0, 2160.0))
    expected_s = 640.0 / 2880.0
    assert math.isclose(sc.fx_px, 3000.0 * expected_s, rel_tol=1e-12)
    assert math.isclose(sc.fy_px, 3000.0 * expected_s, rel_tol=1e-12)
    assert math.isclose(sc.cx_px, (2000.0 - 560.0) * expected_s, rel_tol=1e-12)
    assert math.isclose(sc.cy_px, (1500.0 - 420.0) * expected_s, rel_tol=1e-12)
    assert math.isclose(sc.skew_px, 10.0 * expected_s, rel_tol=1e-12)


def test_camera_skew_and_brown_conrady_roundtrip_and_identity_fastpath() -> None:
    cfg = CameraIntrinsicsConfig(
        output_width_px=640,
        output_height_px=480,
        pre_correction_active_array_size_px=(4000, 3000),
        lens_intrinsic_calibration=(2943.75, 2900.0, 2010.0, 1490.0, 25.0),
        lens_distortion=(-0.12, 0.04, -0.008, 0.002, -0.0015),
        distortion_correction_mode="OFF",
    )
    cam = CameraModel(cfg)
    rng = np.random.default_rng(42)
    xy_u = rng.uniform(low=[-0.6, -0.45], high=[0.6, 0.45], size=(50, 2))
    uv_d = cam.normalized_to_pixel_distorted(xy_u)
    xy_u_rec = cam.pixel_to_normalized(uv_d)
    assert float(np.max(np.abs(xy_u_rec - xy_u))) < 1e-9

    # Skew-aware inverse identity check against np.linalg.solve(K, [u, v, 1]).
    k_mat = cam.intrinsics.as_matrix()
    uv_test = np.array([[100.0, 420.0], [510.0, 75.0]])
    xy_d_cam = cam.pixel_to_distorted_normalized(uv_test)
    xy_d_ref = np.array(
        [np.linalg.solve(k_mat, [u, v, 1.0])[:2] for u, v in uv_test], dtype=np.float64
    )
    np.testing.assert_allclose(xy_d_cam, xy_d_ref, atol=1e-14)

    # HAL distortion_correction_mode != OFF bypasses Brown-Conrady distortion.
    cfg_hal = CameraIntrinsicsConfig(
        output_width_px=640,
        output_height_px=480,
        pre_correction_active_array_size_px=(4000, 3000),
        lens_intrinsic_calibration=(2943.75, 2943.75, 2000.0, 1500.0, 0.0),
        lens_distortion=(-0.2, 0.1, 0.0, 0.0, 0.0),
        distortion_correction_mode="HIGH_QUALITY",
    )
    cam_hal = CameraModel(cfg_hal)
    np.testing.assert_array_equal(cam_hal.distort_normalized(xy_u), xy_u)
    np.testing.assert_array_equal(cam_hal.undistort_normalized(xy_u), xy_u)


def test_timestamp_normalization_and_nominal_r_bc() -> None:
    assert normalize_camera_timestamp_ns(1234, "REALTIME", 999) == 1234
    assert normalize_camera_timestamp_ns(1234, "UNKNOWN", 500) == 1734
    assert normalize_camera_timestamp_ns(1234, "UNKNOWN", -200) == 1034

    r90 = nominal_r_bc(90)
    expected_90 = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    np.testing.assert_allclose(r90, expected_90, atol=1e-15)
    for deg in (0, 90, 180, 270):
        r = nominal_r_bc(deg)
        np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-14)
        assert math.isclose(float(np.linalg.det(r)), 1.0, abs_tol=1e-14)


# ---------------------------------------------------------------------------
# AC-02: SO(3) & S^2 manifold invariants (small, general, near-pi, face-down)
# ---------------------------------------------------------------------------


def test_so3_s2_invariants_and_gravity_alignment() -> None:
    cases = [
        np.zeros(3),
        np.array([1e-10, -2e-10, 1.5e-10]),
        np.array([0.3, -0.5, 0.7]),
        (math.pi - 1e-6) * np.array([1.0, 0.0, 0.0]),
        (math.pi - 1e-6) * np.array([0.0, 0.6, -0.8]),
        math.pi * np.array([0.0, 1.0, 0.0]),
        math.pi * np.array([-0.6, 0.8, 0.0]),
    ]
    for phi in cases:
        r = exp_so3(phi)
        np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-13)
        assert math.isclose(float(np.linalg.det(r)), 1.0, abs_tol=1e-13)
        phi_rec = log_so3(r)
        r_rec = exp_so3(phi_rec)
        np.testing.assert_allclose(r_rec, r, atol=1e-10)
        if np.linalg.norm(phi) < math.pi - 1e-4:
            jr = right_jacobian_so3(phi)
            jr_inv = right_jacobian_inv_so3(phi)
            np.testing.assert_allclose(jr @ jr_inv, np.eye(3), atol=1e-12)

    for n in ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.2, -0.7, 0.68556546]):
        n_arr = np.asarray(n, dtype=np.float64)
        n_arr /= np.linalg.norm(n_arr)
        b_n = s2_tangent_basis(n_arr)
        np.testing.assert_allclose(b_n.T @ b_n, np.eye(2), atol=1e-14)
        np.testing.assert_allclose(b_n.T @ n_arr, np.zeros(2), atol=1e-14)
        n_pert = exp_s2(n_arr, b_n @ np.array([0.1, -0.05]))
        assert math.isclose(float(np.linalg.norm(n_pert)), 1.0, abs_tol=1e-14)

    # Gravity alignment including face-down (u_z < 0).
    for a_mean in ([0.0, 0.0, 9.81], [2.0, -3.0, 9.1], [0.0, 0.0, -9.81], [-1.0, 0.5, -9.7]):
        a_vec = np.asarray(a_mean, dtype=np.float64)
        r0 = gravity_aligned_rotation(a_vec)
        np.testing.assert_allclose(r0.T @ r0, np.eye(3), atol=1e-14)
        assert math.isclose(float(np.linalg.det(r0)), 1.0, abs_tol=1e-14)
        u_aligned = r0 @ (a_vec / np.linalg.norm(a_vec))
        np.testing.assert_allclose(u_aligned, np.array([0.0, 0.0, 1.0]), atol=1e-12)


# ---------------------------------------------------------------------------
# AC-03: Synthetic 640x480 Shi-Tomasi grid bucketing, IC-KLT RMSE & FB check
# ---------------------------------------------------------------------------


def test_shi_tomasi_grid_and_ic_klt_accuracy_and_fb_rejection() -> None:
    cfg = KltConfig()
    fx, fy, cx, cy = 471.0, 471.0, 320.0, 240.0
    r_bc = nominal_r_bc(90)
    r_i = np.eye(3, dtype=np.float64)
    p_i = np.zeros(3, dtype=np.float64)
    r_j = exp_so3(np.array([0.005, -0.006, 0.015], dtype=np.float64))
    p_j = np.array([0.02, -0.015, -0.01], dtype=np.float64)
    n_true = r_bc @ np.array([0.05, -0.04, 0.99794789], dtype=np.float64)
    d_true = 2.0
    h_ji = compute_planar_homography(r_i, p_i, r_j, p_j, r_bc, np.zeros(3), n_true, d_true)

    img_i = _warp_image_homography(np.eye(3), fx, fy, cx, cy)
    pyr_i = build_image_pyramid(img_i, num_levels=3)

    tracks, next_id = detect_features_shi_tomasi_grid(pyr_i[0], [], cfg, next_track_id=1)
    assert next_id == len(tracks) + 1
    assert len(tracks) >= 60

    # Verify grid bucketing spreads features across many cells (not clustered).
    cells = {(int(t.u_px // 80), int(t.v_px // 80)) for t in tracks}
    assert len(cells) >= 30

    pts_i = np.array([[t.u_px, t.v_px] for t in tracks], dtype=np.float32)

    # Test both additive AE offsets (+30, -30) and multiplicative AE gains (0.85x, 1.15x).
    img_j_occ_src: NDArray[np.uint8] | None = None
    occ_pt_src: NDArray[np.float32] | None = None
    occ_pt_dst: NDArray[np.float64] | None = None
    for gain, offset in ((1.0, 0.0), (1.0, 30.0), (1.0, -30.0), (0.85, 0.0), (1.15, 0.0)):
        img_j = _warp_image_homography(h_ji, fx, fy, cx, cy, ae_gain=gain, ae_offset=offset)
        pyr_j = build_image_pyramid(img_j, num_levels=3)
        res = track_ic_klt_pyramid(pyr_i, pyr_j, pts_i, cfg, run_fb_check=True)
        assert int(np.sum(res.valid_mask)) >= 50

        valid_i = pts_i[res.valid_mask].astype(np.float64)
        valid_j = res.pts_j_px[res.valid_mask].astype(np.float64)
        xy_i = np.column_stack(
            ((valid_i[:, 0] - cx) / fx, (valid_i[:, 1] - cy) / fy, np.ones(len(valid_i)))
        )
        proj = (h_ji @ xy_i.T).T
        gt_j = np.column_stack(
            (fx * proj[:, 0] / proj[:, 2] + cx, fy * proj[:, 1] / proj[:, 2] + cy)
        )
        rmse_px = float(np.sqrt(np.mean(np.sum((valid_j - gt_j) ** 2, axis=1))))
        assert rmse_px < 0.15, (
            f"IC-KLT RMSE too high for gain={gain}, offset={offset}: {rmse_px:.4f} px"
        )
        if gain == 1.15 and offset == 0.0:
            img_j_occ_src = img_j
            occ_pt_src = valid_i[0:1].astype(np.float32)
            occ_pt_dst = valid_j[0]

    assert img_j_occ_src is not None and occ_pt_src is not None and occ_pt_dst is not None
    # Inject occlusion patch over one tracked point and verify FB check rejects it.
    img_j_occ = img_j_occ_src.copy()
    oc_u = round(float(occ_pt_dst[0]))
    oc_v = round(float(occ_pt_dst[1]))
    img_j_occ[max(0, oc_v - 12) : oc_v + 12, max(0, oc_u - 12) : oc_u + 12] = 0
    pyr_j_occ = build_image_pyramid(img_j_occ, num_levels=3)
    res_occ = track_ic_klt_pyramid(pyr_i, pyr_j_occ, occ_pt_src, cfg, run_fb_check=True)
    assert not bool(res_occ.valid_mask[0])


# ---------------------------------------------------------------------------
# AC-04: Gyro derotation & expansion rate alpha_z
# ---------------------------------------------------------------------------


def test_gyro_derotation_pure_rotation_and_approach_recede() -> None:
    cfg = KltConfig()
    fx = 471.0
    dt = 0.033
    rng = np.random.default_rng(7)
    u_bar_i = rng.uniform(low=[-0.5, -0.35], high=[0.5, 0.35], size=(40, 2))
    hom_i = np.hstack((u_bar_i, np.ones((40, 1))))

    # (a) Pure wrist rotation 60 deg/s (~1.047 rad/s): residual < 0.2 px, |alpha_z| < 0.02 s^-1.
    omega_c = np.array([0.45, -0.80, 0.50], dtype=np.float64)
    d_r = exp_so3(-omega_c * dt)
    p_rot = (d_r @ hom_i.T).T
    u_bar_j_rot = p_rot[:, 0:2] / p_rot[:, 2:3]
    flow_rot = compute_derotated_flow_and_expansion(u_bar_i, u_bar_j_rot, d_r, dt, cfg)
    assert flow_rot.valid
    assert float(np.max(flow_rot.derotated_disp_norm) * fx) < 0.2
    assert abs(flow_rot.alpha_z_s_inv) < 0.02

    # (b) Approach (+0.3 m/s) & recede (-0.3 m/s) at Z = 1.5 m combined with wrist rotation.
    z_m = 1.5
    for v_cz in (0.3, -0.3):
        alpha_z_true = v_cz / z_m
        p_w = hom_i * z_m
        p_cj = (d_r @ (p_w - np.array([0.0, 0.0, v_cz * dt])).T).T
        u_bar_j = p_cj[:, 0:2] / p_cj[:, 2:3]
        flow = compute_derotated_flow_and_expansion(u_bar_i, u_bar_j, d_r, dt, cfg)
        assert flow.valid
        assert math.isclose(flow.expansion_rate_s_inv, flow.alpha_z_s_inv, abs_tol=1e-15)
        assert math.isclose(flow.z_dot_over_z_s_inv, -flow.alpha_z_s_inv, abs_tol=1e-15)
        assert np.sign(flow.alpha_z_s_inv) == np.sign(v_cz)
        rel_err = abs(flow.alpha_z_s_inv - alpha_z_true) / abs(alpha_z_true)
        assert rel_err < 0.10, f"alpha_z rel error {rel_err:.4f} >= 0.10"


# ---------------------------------------------------------------------------
# AC-05: Textureless white wall rejection & focal-scaled covariance
# ---------------------------------------------------------------------------


def test_structure_tensor_white_wall_rejection_and_cov_scaling() -> None:
    rng = np.random.default_rng(123)
    klt_cfg = KltConfig()
    st_cfg = StructureTensorConfig()
    for sigma_i in (1.5, 2.5):
        white = np.clip(200.0 + rng.normal(0.0, sigma_i, size=(480, 640)), 0.0, 255.0).astype(
            np.float32
        )
        tracks, _ = detect_features_shi_tomasi_grid(white, [], klt_cfg)
        assert len(tracks) == 0
        ix, iy = compute_gradients(white)
        _, lmin = compute_structure_tensor(ix, iy, 320.0, 240.0, radius=7)
        assert lmin < st_cfg.lambda_th
        assert compute_visual_covariance(lmin, 471.0, 471.0, st_cfg) is None

    # Textured wall yields focal-scaled diagonal covariance.
    cov = compute_visual_covariance(25000.0, 471.0, 471.0, st_cfg)
    assert cov is not None
    expected_var = 2.0 * (1.0 / (471.0 * 471.0))
    np.testing.assert_allclose(cov, np.diag([expected_var, expected_var]), rtol=1e-12)


# ---------------------------------------------------------------------------
# AC-06: Async IMU merge, SO(3) invariants, PSD cov, Monte-Carlo, repropagation
# ---------------------------------------------------------------------------


def test_imu_async_merge_gap_guard_and_repropagation() -> None:
    cfg = ImuNoiseConfig()
    t_i = 1_000_000_000
    t_j = 1_040_000_000
    gyro = [
        RawImuSample(t_i - 4_000_000, "gyro", np.array([0.1, 0.0, 0.0])),
        RawImuSample(t_i + 10_000_000, "gyro", np.array([0.2, 0.0, 0.0])),
        # Duplicate timestamp dt == 0 must be deduplicated cleanly.
        RawImuSample(t_i + 10_000_000, "gyro", np.array([0.25, 0.0, 0.0])),
        RawImuSample(t_i + 25_000_000, "gyro", np.array([0.3, 0.0, 0.0])),
        RawImuSample(t_j + 5_000_000, "gyro", np.array([0.35, 0.0, 0.0])),
    ]
    acc = [
        RawImuSample(t_i + 2_000_000, "acc", np.array([0.0, 0.0, 9.8])),
        RawImuSample(t_i + 18_000_000, "acc", np.array([0.1, 0.0, 9.8])),
        RawImuSample(t_j - 2_000_000, "acc", np.array([0.2, 0.0, 9.8])),
    ]
    merged, valid = merge_and_clip_imu_samples(gyro, acc, t_i, t_j, max_gap_s=cfg.imu_max_gap_s)
    assert valid
    assert math.isclose(merged[-1].t_s - merged[0].t_s, (t_j - t_i) * 1e-9, abs_tol=1e-12)
    assert all(merged[k + 1].t_s > merged[k].t_s for k in range(len(merged) - 1))

    # Gap > 50 ms sets imu_valid = False.
    t_j_gap = t_i + 120_000_000
    gyro_gap = [
        RawImuSample(t_i, "gyro", np.zeros(3)),
        RawImuSample(t_i + 80_000_000, "gyro", np.zeros(3)),
        RawImuSample(t_j_gap, "gyro", np.zeros(3)),
    ]
    _, valid_gap = merge_and_clip_imu_samples(gyro_gap, acc, t_i, t_j_gap, max_gap_s=0.050)
    assert not valid_gap

    # Repropagation thresholds.
    pre = ImuPreintegrator(cfg)
    r0 = pre.integrate(merged, np.zeros(3), np.zeros(3))
    np.testing.assert_allclose(r0.delta_r.T @ r0.delta_r, np.eye(3), atol=1e-12)
    assert math.isclose(float(np.linalg.det(r0.delta_r)), 1.0, abs_tol=1e-12)
    np.testing.assert_allclose(r0.covariance_15x15, r0.covariance_15x15.T, atol=1e-15)
    eigvals = np.linalg.eigvalsh(r0.covariance_15x15)
    assert float(np.min(eigvals)) >= -1e-15

    assert not needs_repropagation(
        np.array([0.04, 0.0, 0.0]), np.zeros(3), np.zeros(3), np.zeros(3), cfg
    )
    assert needs_repropagation(
        np.array([0.06, 0.0, 0.0]), np.zeros(3), np.zeros(3), np.zeros(3), cfg
    )
    assert needs_repropagation(
        np.zeros(3), np.array([0.0, 0.55, 0.0]), np.zeros(3), np.zeros(3), cfg
    )
    r1 = pre.repropagate(np.array([0.06, 0.0, 0.0]), np.zeros(3))
    assert not np.allclose(r1.delta_r, r0.delta_r)


def test_imu_covariance_monte_carlo_consistency() -> None:
    cfg = ImuNoiseConfig(
        sigma_g_rad_s_sqrt_hz=4.0e-3,
        sigma_a_m_s2_sqrt_hz=4.0e-2,
    )
    dt = 0.004
    n_steps = 40
    times = [m * dt for m in range(n_steps + 1)]
    gyro_true = [
        np.array([0.4 * math.sin(0.1 * m), -0.3, 0.25 * math.cos(0.1 * m)])
        for m in range(n_steps + 1)
    ]
    acc_true = [np.array([0.5, -0.4, 9.81 + 0.3 * math.sin(0.2 * m)]) for m in range(n_steps + 1)]
    nom_samples = [MergedImuSample(times[m], gyro_true[m], acc_true[m]) for m in range(n_steps + 1)]
    pre = ImuPreintegrator(cfg)
    nom = pre.integrate(nom_samples, np.zeros(3), np.zeros(3))

    rng = np.random.default_rng(2026)
    n_trials = 300
    errs = np.zeros((n_trials, 9), dtype=np.float64)
    sg_d = cfg.sigma_g_rad_s_sqrt_hz / math.sqrt(dt)
    sa_d = cfg.sigma_a_m_s2_sqrt_hz / math.sqrt(dt)
    for k in range(n_trials):
        noisy = [
            MergedImuSample(
                times[m],
                gyro_true[m] + rng.normal(0.0, sg_d, size=3),
                acc_true[m] + rng.normal(0.0, sa_d, size=3),
            )
            for m in range(n_steps + 1)
        ]
        res = pre.integrate(noisy, np.zeros(3), np.zeros(3))
        errs[k, 0:3] = log_so3(nom.delta_r.T @ res.delta_r)
        errs[k, 3:6] = res.delta_v_m_s - nom.delta_v_m_s
        errs[k, 6:9] = res.delta_p_m - nom.delta_p_m

    cov_emp = np.cov(errs, rowvar=False)
    std_emp = np.sqrt(np.diag(cov_emp))
    std_theo = np.sqrt(np.diag(nom.covariance_9x9))
    ratio = std_emp / std_theo
    assert np.all((ratio > 0.75) & (ratio < 1.30)), f"MC std ratio out of range: {ratio}"


# ---------------------------------------------------------------------------
# AC-07: Central finite differences (< 1e-6) for ALL 5+10+6 Jacobian blocks
# ---------------------------------------------------------------------------


def _imu_block_fd_err(
    si: PoseState,
    sj: PoseState,
    nom: ImuPreintegrationResult,
    g_w: Float64Array,
    eps: float,
) -> float:
    fac = evaluate_imu_residual_and_jacobians(si, sj, nom, g_w)

    def _r(a: PoseState, b: PoseState) -> Float64Array:
        return evaluate_imu_residual_and_jacobians(a, b, nom, g_w).residual

    def _pert_r(s: PoseState, d: Float64Array) -> PoseState:
        return PoseState(
            s.rotation_wb @ exp_so3(d),
            s.position_w_m,
            s.velocity_w_m_s,
            s.gyro_bias_rad_s,
            s.acc_bias_m_s2,
        )

    def _pert_p(s: PoseState, d: Float64Array) -> PoseState:
        return PoseState(
            s.rotation_wb,
            s.position_w_m + d,
            s.velocity_w_m_s,
            s.gyro_bias_rad_s,
            s.acc_bias_m_s2,
        )

    def _pert_v(s: PoseState, d: Float64Array) -> PoseState:
        return PoseState(
            s.rotation_wb,
            s.position_w_m,
            s.velocity_w_m_s + d,
            s.gyro_bias_rad_s,
            s.acc_bias_m_s2,
        )

    def _pert_bg(s: PoseState, d: Float64Array) -> PoseState:
        return PoseState(
            s.rotation_wb,
            s.position_w_m,
            s.velocity_w_m_s,
            s.gyro_bias_rad_s + d,
            s.acc_bias_m_s2,
        )

    def _pert_ba(s: PoseState, d: Float64Array) -> PoseState:
        return PoseState(
            s.rotation_wb,
            s.position_w_m,
            s.velocity_w_m_s,
            s.gyro_bias_rad_s,
            s.acc_bias_m_s2 + d,
        )

    blocks = [
        (fac.j_phi_i, lambda d: _r(_pert_r(si, d), sj)),
        (fac.j_p_i, lambda d: _r(_pert_p(si, d), sj)),
        (fac.j_v_i, lambda d: _r(_pert_v(si, d), sj)),
        (fac.j_bg_i, lambda d: _r(_pert_bg(si, d), sj)),
        (fac.j_ba_i, lambda d: _r(_pert_ba(si, d), sj)),
        (fac.j_phi_j, lambda d: _r(si, _pert_r(sj, d))),
        (fac.j_p_j, lambda d: _r(si, _pert_p(sj, d))),
        (fac.j_v_j, lambda d: _r(si, _pert_v(sj, d))),
        (fac.j_bg_j, lambda d: _r(si, _pert_bg(sj, d))),
        (fac.j_ba_j, lambda d: _r(si, _pert_ba(sj, d))),
    ]
    max_err = 0.0
    for j_ana, fn in blocks:
        for axis in range(3):
            step = np.zeros(3)
            step[axis] = eps
            fd = (fn(step) - fn(-step)) / (2.0 * eps)
            max_err = max(max_err, float(np.max(np.abs(fd - j_ana[:, axis]))))
    return max_err


def _vis_block_fd_err(
    r_i: Float64Array,
    p_i: Float64Array,
    r_j: Float64Array,
    p_j: Float64Array,
    r_bc: Float64Array,
    p_bc: Float64Array,
    n_w: Float64Array,
    d_m: float,
    u_bar_i: Float64Array,
    uv_bar_j: Float64Array,
    eps: float,
) -> float:
    vis = evaluate_visual_residual_and_jacobians(
        r_i, p_i, r_j, p_j, r_bc, p_bc, n_w, d_m, u_bar_i, uv_bar_j
    )
    assert vis.valid
    h_ji = compute_planar_homography(r_i, p_i, r_j, p_j, r_bc, p_bc, n_w, d_m)
    ph = h_ji @ u_bar_i
    np.testing.assert_allclose(vis.residual, uv_bar_j - ph[:2] / ph[2], atol=1e-13)
    b_n = s2_tangent_basis(n_w)

    def _vr(
        ri: Float64Array,
        pi: Float64Array,
        rj: Float64Array,
        pj: Float64Array,
        nw: Float64Array,
        dm: float,
    ) -> Float64Array:
        return evaluate_visual_residual_and_jacobians(
            ri, pi, rj, pj, r_bc, p_bc, nw, dm, u_bar_i, uv_bar_j
        ).residual

    max_err = 0.0
    for axis in range(3):
        step = np.zeros(3)
        step[axis] = eps
        fd_pj = (
            _vr(r_i, p_i, r_j, p_j + step, n_w, d_m) - _vr(r_i, p_i, r_j, p_j - step, n_w, d_m)
        ) / (2.0 * eps)
        fd_phij = (
            _vr(r_i, p_i, r_j @ exp_so3(step), p_j, n_w, d_m)
            - _vr(r_i, p_i, r_j @ exp_so3(-step), p_j, n_w, d_m)
        ) / (2.0 * eps)
        fd_pi = (
            _vr(r_i, p_i + step, r_j, p_j, n_w, d_m) - _vr(r_i, p_i - step, r_j, p_j, n_w, d_m)
        ) / (2.0 * eps)
        fd_phii = (
            _vr(r_i @ exp_so3(step), p_i, r_j, p_j, n_w, d_m)
            - _vr(r_i @ exp_so3(-step), p_i, r_j, p_j, n_w, d_m)
        ) / (2.0 * eps)
        max_err = max(
            max_err,
            float(np.max(np.abs(fd_pj - vis.j_p_j[:, axis]))),
            float(np.max(np.abs(fd_phij - vis.j_phi_j[:, axis]))),
            float(np.max(np.abs(fd_pi - vis.j_p_i[:, axis]))),
            float(np.max(np.abs(fd_phii - vis.j_phi_i[:, axis]))),
        )
    fd_d = (_vr(r_i, p_i, r_j, p_j, n_w, d_m + eps) - _vr(r_i, p_i, r_j, p_j, n_w, d_m - eps)) / (
        2.0 * eps
    )
    max_err = max(max_err, float(np.max(np.abs(fd_d - vis.j_d[:, 0]))))
    for axis in range(2):
        xi = np.zeros(2)
        xi[axis] = eps
        n_p = exp_s2(n_w, b_n @ xi)
        n_m = exp_s2(n_w, b_n @ (-xi))
        fd_xi = (_vr(r_i, p_i, r_j, p_j, n_p, d_m) - _vr(r_i, p_i, r_j, p_j, n_m, d_m)) / (
            2.0 * eps
        )
        max_err = max(max_err, float(np.max(np.abs(fd_xi - vis.j_xi_pi[:, axis]))))
    return max_err


def test_all_analytic_jacobians_match_central_finite_differences() -> None:
    rng = np.random.default_rng(99)
    eps = 1e-6
    cfg = ImuNoiseConfig()
    pre = ImuPreintegrator(cfg)
    max_err_bias = 0.0
    max_err_imu = 0.0
    max_err_vis = 0.0

    for _ in range(5):
        dt = 0.005
        samples = [
            MergedImuSample(
                m * dt,
                rng.uniform(-1.5, 1.5, size=3),
                rng.uniform(-4.0, 4.0, size=3) + np.array([0.0, 0.0, 9.81]),
            )
            for m in range(21)
        ]
        bg_bar = rng.uniform(-0.05, 0.05, size=3)
        ba_bar = rng.uniform(-0.2, 0.2, size=3)
        nom = pre.integrate(samples, bg_bar, ba_bar)

        for axis in range(3):
            step = np.zeros(3)
            step[axis] = eps
            p_gp = pre.integrate(samples, bg_bar + step, ba_bar)
            p_gm = pre.integrate(samples, bg_bar - step, ba_bar)
            p_ap = pre.integrate(samples, bg_bar, ba_bar + step)
            p_am = pre.integrate(samples, bg_bar, ba_bar - step)
            fd_j_r_bg = log_so3(p_gm.delta_r.T @ p_gp.delta_r) / (2.0 * eps)
            fd_j_v_bg = (p_gp.delta_v_m_s - p_gm.delta_v_m_s) / (2.0 * eps)
            fd_j_v_ba = (p_ap.delta_v_m_s - p_am.delta_v_m_s) / (2.0 * eps)
            fd_j_p_bg = (p_gp.delta_p_m - p_gm.delta_p_m) / (2.0 * eps)
            fd_j_p_ba = (p_ap.delta_p_m - p_am.delta_p_m) / (2.0 * eps)
            max_err_bias = max(
                max_err_bias,
                float(np.max(np.abs(fd_j_r_bg - nom.j_r_bg[:, axis]))),
                float(np.max(np.abs(fd_j_v_bg - nom.j_v_bg[:, axis]))),
                float(np.max(np.abs(fd_j_v_ba - nom.j_v_ba[:, axis]))),
                float(np.max(np.abs(fd_j_p_bg - nom.j_p_bg[:, axis]))),
                float(np.max(np.abs(fd_j_p_ba - nom.j_p_ba[:, axis]))),
            )

        si = PoseState(
            exp_so3(rng.uniform(-0.8, 0.8, size=3)),
            rng.uniform(-1.0, 1.0, size=3),
            rng.uniform(-1.0, 1.0, size=3),
            bg_bar + rng.uniform(-0.02, 0.02, size=3),
            ba_bar + rng.uniform(-0.1, 0.1, size=3),
        )
        sj = PoseState(
            exp_so3(rng.uniform(-0.8, 0.8, size=3)),
            rng.uniform(-1.0, 1.0, size=3),
            rng.uniform(-1.0, 1.0, size=3),
            bg_bar + rng.uniform(-0.02, 0.02, size=3),
            ba_bar + rng.uniform(-0.1, 0.1, size=3),
        )
        max_err_imu = max(max_err_imu, _imu_block_fd_err(si, sj, nom, cfg.gravity_world_m_s2, eps))

        r_bc = nominal_r_bc(90)
        p_bc = rng.uniform(-0.05, 0.05, size=3)
        r_ci = si.rotation_wb @ r_bc
        n_w = r_ci @ np.array([rng.uniform(-0.2, 0.2), rng.uniform(-0.2, 0.2), 1.0])
        n_w /= np.linalg.norm(n_w)
        d_m = float(np.dot(n_w, si.position_w_m + si.rotation_wb @ p_bc) + rng.uniform(1.2, 2.8))
        sj_r = si.rotation_wb @ exp_so3(rng.uniform(-0.08, 0.08, size=3))
        sj_p = si.position_w_m + rng.uniform(-0.15, 0.15, size=3)
        u_bar_i = np.array([rng.uniform(-0.3, 0.3), rng.uniform(-0.25, 0.25), 1.0])
        uv_bar_j = rng.uniform(-0.3, 0.3, size=2)
        max_err_vis = max(
            max_err_vis,
            _vis_block_fd_err(
                si.rotation_wb,
                si.position_w_m,
                sj_r,
                sj_p,
                r_bc,
                p_bc,
                n_w,
                d_m,
                u_bar_i,
                uv_bar_j,
                eps,
            ),
        )

    assert max_err_bias < 1e-6, f"bias FD max_err={max_err_bias}"
    assert max_err_imu < 1e-6, f"imu FD max_err={max_err_imu}"
    assert max_err_vis < 1e-6, f"vis FD max_err={max_err_vis}"


# ---------------------------------------------------------------------------
# AC-08: Two-step init, moving gyro bias calibration, plane-switch N_fail=3
# ---------------------------------------------------------------------------


def test_two_step_init_and_plane_switch_and_keyframe_policy() -> None:
    cfg = VioFrontendConfig(camera=_make_rmx3461_cam_cfg())
    r_bc = nominal_r_bc(90)
    rng = np.random.default_rng(55)

    # Quasi-static inertial init.
    bg_true = np.array([0.015, -0.02, 0.01], dtype=np.float64)
    acc_stat = np.tile(np.array([0.5, -0.8, 9.76]), (60, 1)) + rng.normal(0.0, 0.02, size=(60, 3))
    gyro_stat = np.tile(bg_true, (60, 1)) + rng.normal(0.0, 0.003, size=(60, 3))
    init_res = initialize_imu_quasi_static(acc_stat, gyro_stat, cfg.init)
    assert init_res.valid and init_res.is_quasi_static
    assert float(np.linalg.norm(init_res.gyro_bias_rad_s - bg_true)) < 0.005

    # Moving gyro bias calibration convergence.
    pre = ImuPreintegrator(cfg.imu)
    pairs_r_vis: list[Float64Array] = []
    pairs_pre = []
    bg_wrong = np.zeros(3)
    for k in range(5):
        omega_true = np.array([0.4 * (k % 2 + 1), -0.5, 0.3 * (1 if k % 2 == 0 else -1)])
        samples = [
            MergedImuSample(m * 0.005, omega_true + bg_true, np.array([0.0, 0.0, 9.81]))
            for m in range(11)
        ]
        p_wrong = pre.integrate(samples, bg_wrong, np.zeros(3))
        p_true = pre.integrate(samples, bg_true, np.zeros(3))
        r_ckp1_ck = r_bc.T @ p_true.delta_r.T @ r_bc
        pairs_r_vis.append(r_ckp1_ck)
        pairs_pre.append(p_wrong)
    cal = calibrate_gyro_bias_moving(pairs_r_vis, pairs_pre, r_bc)
    assert cal.valid
    assert float(np.linalg.norm(cal.bg0_est_rad_s - bg_true)) < 1e-3

    # Plane init: (a) textured parallax noiseless (< 0.1 deg) & noisy (< 1.5 deg).
    r_0 = init_res.rotation_wb0
    p_0 = np.zeros(3)
    r_c0 = r_0 @ r_bc
    n_c0_true = np.array([0.22, -0.18, 0.958749185], dtype=np.float64)
    n_c0_true /= np.linalg.norm(n_c0_true)
    n_true = r_c0 @ n_c0_true
    d_true = 1.6
    r_j = r_0 @ exp_so3(np.array([0.04, -0.05, 0.02]))
    p_j = np.array([0.22, -0.15, 0.08], dtype=np.float64)
    h_ji = compute_planar_homography(r_0, p_0, r_j, p_j, r_bc, np.zeros(3), n_true, d_true)
    u_bar_i = rng.uniform(low=[-0.45, -0.35], high=[0.45, 0.35], size=(40, 2))
    proj = (h_ji @ np.hstack((u_bar_i, np.ones((40, 1)))).T).T
    u_bar_j = proj[:, 0:2] / proj[:, 2:3]
    lam_hi = np.full(40, 15000.0)
    d_r_cj_ci = (r_j @ r_bc).T @ r_c0
    sonar = SonarScalePrior(tau_echo_s=2.0 * d_true / 346.45, speed_of_sound_m_s=346.45, psr=12.0)

    pi_clean = initialize_plane(
        u_bar_i,
        u_bar_j,
        lam_hi,
        471.0,
        471.0,
        r_0,
        p_0,
        r_bc,
        np.zeros(3),
        d_r_cj_ci,
        cfg,
        seed=1,
        sonar_prior=sonar,
    )
    assert pi_clean.used_homography_init and pi_clean.metric_scale_initialized
    ang_clean_deg = math.degrees(
        math.acos(float(np.clip(np.dot(pi_clean.normal_w, n_true), -1.0, 1.0)))
    )
    assert ang_clean_deg < 0.1
    assert float(np.dot(r_c0.T @ pi_clean.normal_w, np.array([0.0, 0.0, 1.0]))) > 0.0
    assert math.isclose(pi_clean.offset_m, d_true, abs_tol=1e-9)

    u_bar_j_noisy = u_bar_j + rng.normal(0.0, 0.3 / 471.0, size=u_bar_j.shape)
    pi_noisy = initialize_plane(
        u_bar_i,
        u_bar_j_noisy,
        lam_hi,
        471.0,
        471.0,
        r_0,
        p_0,
        r_bc,
        np.zeros(3),
        d_r_cj_ci,
        cfg,
        seed=2,
    )
    assert pi_noisy.used_homography_init and not pi_noisy.metric_scale_initialized
    ang_noisy_deg = math.degrees(
        math.acos(float(np.clip(np.dot(pi_noisy.normal_w, n_true), -1.0, 1.0)))
    )
    assert ang_noisy_deg < 1.5

    # (b) Stationary/pure rotation fallback -> n_0 = +R_C0 e_3.
    p_rot = (d_r_cj_ci @ np.hstack((u_bar_i, np.ones((40, 1)))).T).T
    u_bar_j_pure_rot = p_rot[:, 0:2] / p_rot[:, 2:3]
    pi_stat = initialize_plane(
        u_bar_i, u_bar_j_pure_rot, lam_hi, 471.0, 471.0, r_0, p_0, r_bc, np.zeros(3), d_r_cj_ci, cfg
    )
    assert not pi_stat.used_homography_init
    np.testing.assert_allclose(pi_stat.normal_w, r_c0[:, 2], atol=1e-14)
    assert math.isclose(pi_stat.normal_prior_sigma_rad, math.radians(20.0), abs_tol=1e-12)

    # (c) Textureless fallback -> n_0 = +R_C0 e_3.
    pi_texless = initialize_plane(
        u_bar_i,
        u_bar_j,
        np.full(40, 100.0),
        471.0,
        471.0,
        r_0,
        p_0,
        r_bc,
        np.zeros(3),
        d_r_cj_ci,
        cfg,
    )
    assert not pi_texless.used_homography_init
    np.testing.assert_allclose(pi_texless.normal_w, r_c0[:, 2], atol=1e-14)

    # (d) Plane-switch on predicted H_ji(X_hat) triggers at N_fail = 3 while free RANSAC stays ~1.0.
    n_wall2 = r_c0 @ np.array([-0.45, 0.25, 0.85732140997])
    n_wall2 /= np.linalg.norm(n_wall2)
    h_wall2 = compute_planar_homography(r_0, p_0, r_j, p_j, r_bc, np.zeros(3), n_wall2, 0.9)
    p2 = (h_wall2 @ np.hstack((u_bar_i, np.ones((40, 1)))).T).T
    u_j_wall2 = p2[:, 0:2] / p2[:, 2:3]
    ransac_free = estimate_homography_ransac(
        u_bar_i, u_j_wall2, 471.0, 471.0, InitializationConfig(), seed=3
    )
    assert ransac_free.inlier_ratio > 0.95  # Free RANSAC hides the plane switch!

    ps_cfg = PlaneSwitchConfig()
    fail_cnt = 0
    for step in range(2):
        rho, _, fail_cnt, det = evaluate_plane_switch_model(
            u_bar_i,
            u_j_wall2,
            lam_hi,
            r_0,
            p_0,
            r_j,
            p_j,
            r_bc,
            np.zeros(3),
            n_true,
            d_true,
            471.0,
            471.0,
            fail_cnt,
            ps_cfg,
        )
        assert rho < 0.4 and not det and fail_cnt == step + 1
    # Textureless frame in between must NOT reset fail_cnt.
    _, _, fail_cnt, det = evaluate_plane_switch_model(
        u_bar_i,
        u_j_wall2,
        np.full(40, 50.0),
        r_0,
        p_0,
        r_j,
        p_j,
        r_bc,
        np.zeros(3),
        n_true,
        d_true,
        471.0,
        471.0,
        fail_cnt,
        ps_cfg,
    )
    assert fail_cnt == 2 and not det
    # Third failing textured frame triggers plane_switch_detected.
    rho, _, fail_cnt, det = evaluate_plane_switch_model(
        u_bar_i,
        u_j_wall2,
        lam_hi,
        r_0,
        p_0,
        r_j,
        p_j,
        r_bc,
        np.zeros(3),
        n_true,
        d_true,
        471.0,
        471.0,
        fail_cnt,
        ps_cfg,
    )
    assert rho < 0.4 and fail_cnt == 3 and det

    assert should_create_keyframe(12.5, 0.033, 80, True, cfg)
    assert should_create_keyframe(1.0, 0.165, 80, True, cfg)
    assert should_create_keyframe(1.0, 0.033, 45, True, cfg)
    assert not should_create_keyframe(1.0, 0.033, 45, False, cfg)


# ---------------------------------------------------------------------------
# AC-09: Module D loader (v1 RMX3461 fallback & v2), NaN/Inf guards, Frontend smoke
# ---------------------------------------------------------------------------


def _write_synthetic_session(
    session_dir: Path, schema_version: int, w: int = 640, h: int = 480
) -> None:
    session_dir.mkdir(parents=True, exist_ok=True)
    cam: dict[str, object] = {
        "camera_id": "0",
        "width_px": w,
        "height_px": h,
        "timestamp_source": "UNKNOWN" if schema_version == 2 else "REALTIME",
        "lens_intrinsic_calibration": [2943.75, 2943.75, 2000.0, 1500.0, 0.0],
        "lens_distortion": [0.0, 0.0, 0.0, 0.0, 0.0],
    }
    if schema_version == 2:
        cam["pre_correction_active_array_size"] = [4000, 3000]
        cam["active_array_size"] = [4000, 3000]
        cam["scaler_crop_region"] = [0, 0, 4000, 3000]
        cam["sensor_orientation_deg"] = 90
        cam["distortion_correction_mode"] = "OFF"
    meta = {
        "schema_version": schema_version,
        "session_id": f"syn_v{schema_version}",
        "device_model": "realme RMX3461",
        "clock_offset_boottime_minus_monotonic_ns": 100_000,
        "camera": cam,
    }
    (session_dir / "session_meta.json").write_text(json.dumps(meta), encoding="utf-8")

    vv, uu = np.mgrid[0:h, 0:w].astype(np.float64)
    f0 = np.clip(np.rint(_synthetic_wall_texture(uu, vv)), 0, 255).astype(np.uint8)
    f1 = np.clip(np.rint(_synthetic_wall_texture(uu - 2.0, vv + 1.0)), 0, 255).astype(np.uint8)
    np.concatenate([f0.reshape(-1), f1.reshape(-1)]).tofile(session_dir / "camera_luma.bin")

    with (session_dir / "camera_frames.csv").open("w", encoding="utf-8", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["frame_id", "t_boottime_ns", "width", "height"])
        wr.writerow([1, 1_000_000_000, w, h])
        wr.writerow([2, 1_033_000_000, w, h])

    with (session_dir / "imu.csv").open("w", encoding="utf-8", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["t_boottime_ns", "sensor_type", "x", "y", "z"])
        for k in range(12):
            t_ns = 996_000_000 + k * 4_000_000
            wr.writerow([t_ns, "gyro", 0.0, 0.0, 0.0])
            wr.writerow([t_ns + 1_000_000, "acc", 0.0, 0.0, 9.80665])


def test_module_d_loader_v1_v2_and_frontend_smoke(tmp_path: Path) -> None:
    d1 = tmp_path / "v1"
    _write_synthetic_session(d1, schema_version=1)
    s1 = load_module_d_session(d1)
    assert s1.schema_version == 1 and s1.used_device_fallback
    assert s1.frame_timestamps_boottime_ns[0] == 1_000_000_000
    assert s1.luma_frames.shape == (2, 480, 640)

    d2 = tmp_path / "v2"
    _write_synthetic_session(d2, schema_version=2)
    s2 = load_module_d_session(d2)
    assert s2.schema_version == 2 and not s2.used_device_fallback
    assert s2.frame_timestamps_boottime_ns[0] == 1_000_100_000

    fe = VioFrontend(VioFrontendConfig(camera=s2.camera_config))
    out0 = fe.process_frame(
        s2.frame_ids[0],
        s2.frame_timestamps_boottime_ns[0],
        s2.luma_frames[0],
        s2.gyro_samples,
        s2.acc_samples,
        np.zeros(3),
        np.zeros(3),
    )
    assert out0.is_keyframe and out0.num_valid_tracks >= 50
    out1 = fe.process_frame(
        s2.frame_ids[1],
        s2.frame_timestamps_boottime_ns[1],
        s2.luma_frames[1],
        s2.gyro_samples,
        s2.acc_samples,
        np.zeros(3),
        np.zeros(3),
    )
    assert out1.imu_preint is not None and out1.imu_preint.imu_valid
    assert out1.num_valid_tracks >= 40


def test_vio_frontend_multiframe_keyframes_and_replenishment() -> None:
    """12-frame sequence spans non-keyframes and keyframes with exact dt_ij_s and IMU validity."""
    w, h = 640, 480
    vv, uu = np.mgrid[0:h, 0:w].astype(np.float64)
    cam_cfg = _make_rmx3461_cam_cfg()
    fe_cfg = VioFrontendConfig(camera=cam_cfg)
    fe = VioFrontend(fe_cfg)

    t0_ns = 1_000_000_000
    frame_dt_ns = 33_000_000
    n_frames = 12
    t_end_ns = t0_ns + n_frames * frame_dt_ns

    gyro = [
        RawImuSample(t_ns, "gyro", np.zeros(3, dtype=np.float64))
        for t_ns in range(t0_ns - 4_000_000, t_end_ns + 4_000_001, 4_000_000)
    ]
    acc = [
        RawImuSample(t_ns + 1_000_000, "acc", np.array([0.0, 0.0, 9.80665], dtype=np.float64))
        for t_ns in range(t0_ns - 4_000_000, t_end_ns + 4_000_001, 4_000_000)
    ]

    kf_t_ns = t0_ns
    kf_count = 0
    non_kf_count = 0
    last_kf_next_track_id = 0

    for k in range(n_frames):
        t_ns = t0_ns + k * frame_dt_ns
        shift_x = 0.8 * k
        shift_y = -0.4 * k
        frame = np.clip(
            np.rint(_synthetic_wall_texture(uu - shift_x, vv - shift_y)), 0, 255
        ).astype(np.uint8)
        out = fe.process_frame(k, t_ns, frame, gyro, acc, np.zeros(3), np.zeros(3))
        if k == 0:
            assert out.is_keyframe
            assert out.num_valid_tracks >= 50
            kf_t_ns = t_ns
            kf_count += 1
            last_kf_next_track_id = fe._next_track_id
            continue

        assert out.imu_preint is not None
        assert out.imu_preint.imu_valid is True
        expected_dt_s = (t_ns - kf_t_ns) * 1e-9
        assert math.isclose(out.imu_preint.dt_ij_s, expected_dt_s, abs_tol=1e-9)
        assert out.num_valid_tracks >= 40

        if out.is_keyframe:
            kf_count += 1
            assert len(out.visual_factors) > 0
            kf_t_ns = t_ns
            last_kf_next_track_id = fe._next_track_id
        else:
            non_kf_count += 1
            # Non-keyframe step must NOT mint new track IDs (F-02).
            assert fe._next_track_id == last_kf_next_track_id

    assert kf_count >= 3, f"expected >= 3 keyframes (0, 5, 10), got {kf_count}"
    assert non_kf_count >= 8, f"expected >= 8 non-keyframes, got {non_kf_count}"


def test_nan_inf_rejection_guards() -> None:
    with pytest.raises(ValueError):
        exp_so3(np.array([np.nan, 0.0, 0.0]))
    with pytest.raises(ValueError):
        log_so3(np.full((3, 3), np.inf))
    with pytest.raises(ValueError):
        build_image_pyramid(np.array([[np.nan, 1.0], [2.0, 3.0]], dtype=np.float32))
    assert estimate_homography_dlt(np.array([[np.nan, 0.0]] * 4), np.zeros((4, 2))) is None
    assert compute_visual_covariance(float("nan"), 471.0, 471.0, StructureTensorConfig()) is None
    with pytest.raises(ValueError):
        CameraIntrinsicsConfig(
            lens_intrinsic_calibration=(471.0, 471.0, 320.0, 240.0, float("inf"))
        )
    # Non-finite IMU sample is filtered out rather than poisoning integration.
    s_bad = RawImuSample(1_000_000_000, "gyro", np.array([float("nan"), 0.0, 0.0]))
    s_ok0 = RawImuSample(1_000_000_000, "gyro", np.zeros(3))
    s_ok1 = RawImuSample(1_010_000_000, "gyro", np.zeros(3))
    a_ok = [RawImuSample(1_000_000_000, "acc", np.array([0.0, 0.0, 9.81]))]
    merged, valid = merge_and_clip_imu_samples(
        [s_bad, s_ok0, s_ok1], a_ok, 1_000_000_000, 1_010_000_000
    )
    assert valid and len(merged) == 2


# ---------------------------------------------------------------------------
# AC-10: Deterministic Golden Vector export (< 500 KB)
# ---------------------------------------------------------------------------


def test_module_b_golden_vector_determinism_and_size() -> None:
    path = Path(__file__).resolve().parents[1] / "golden_vectors" / "module_b_vio_frontend.json"
    assert path.exists(), "run export_module_b_golden first"
    size_bytes = path.stat().st_size
    assert size_bytes < 500_000, f"golden JSON exceeds 500 KB: {size_bytes} bytes"
    on_disk = json.loads(path.read_text(encoding="utf-8"))
    rebuilt = json.loads(json.dumps(build_module_b_golden_payload()))
    assert on_disk["expected_decimal_places"] == EXPECTED_DECIMAL_PLACES
    assert rebuilt["expected_decimal_places"] == EXPECTED_DECIMAL_PLACES
    assert on_disk["seed"] == rebuilt["seed"]
    assert on_disk["camera_model"] == rebuilt["camera_model"]
    assert on_disk["so3_s2"] == rebuilt["so3_s2"]
    assert on_disk["imu_preintegration"] == rebuilt["imu_preintegration"]
    assert on_disk["vision_klt"] == rebuilt["vision_klt"]
    assert on_disk["planar_homography"] == rebuilt["planar_homography"]


def test_module_b_golden_canonicalization_preserves_inputs_and_tolerances() -> None:
    reference = {
        "input": [0.1234567890123456],
        "atol": 1e-10,
        "rtol": 1e-9,
        "expected_result": {"values": [0.1234567890123456, -2e-16, 2, True]},
        "nested": {"expected_value": 0.9999999999999999},
    }
    converted = canonicalize_expected_outputs(reference)
    assert converted["input"] == reference["input"]
    assert converted["atol"] == reference["atol"]
    assert converted["rtol"] == reference["rtol"]
    assert converted["expected_result"] == {"values": [0.12345678901235, 0.0, 2, True]}
    assert converted["nested"] == {"expected_value": 1.0}
    assert canonicalize_expected_outputs(converted) == converted
    assert reference["expected_result"]["values"][0] == 0.1234567890123456
