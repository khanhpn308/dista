"""Export deterministic Module B (VIO Frontend) golden vectors for C++17 equivalence tests."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from dataclasses import asdict
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dista_research.camera_model import (
    CameraModel,
    normalize_camera_timestamp_ns,
    scale_camera_intrinsics,
)
from dista_research.imu_preintegration import (
    ImuPreintegrator,
    RawImuSample,
    evaluate_imu_residual_and_jacobians,
    merge_and_clip_imu_samples,
)
from dista_research.planar_homography import (
    compute_planar_homography,
    decompose_homography_malis_vargas,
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
    PoseState,
)
from dista_research.vision_klt import (
    build_image_pyramid,
    compute_derotated_flow_and_expansion,
    compute_gradients,
    compute_structure_tensor,
    compute_visual_covariance,
    track_ic_klt_pyramid,
)

GOLDEN_SEED: int = 20261224


def _git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def _arr_to_list(arr: NDArray[Any]) -> Any:
    return np.asarray(arr).tolist()


def _synthetic_texture_value(x: NDArray[np.float64], y: NDArray[np.float64]) -> NDArray[np.float64]:
    """Smooth high-contrast multi-frequency texture with strong 2D corners (range ~[20, 235])."""
    val = (
        128.0
        + 42.0 * np.sin(0.28 * x + 0.11 * y) * np.cos(0.23 * y - 0.09 * x)
        + 36.0 * np.sin(0.55 * x - 0.37 * y)
        + 30.0 * np.cos(0.49 * y + 0.21 * x)
        + 18.0 * np.sin(0.83 * x) * np.sin(0.77 * y)
    )
    return np.asarray(np.clip(np.rint(val), 0.0, 255.0), dtype=np.float64)


def _build_camera_section() -> dict[str, Any]:
    cfg = CameraIntrinsicsConfig(
        output_width_px=640,
        output_height_px=480,
        pre_correction_active_array_size_px=(4000, 3000),
        lens_intrinsic_calibration=(2943.75, 2943.75, 2000.0, 1500.0, 12.5),
        lens_distortion=(-0.08, 0.025, -0.004, 0.0012, -0.0009),
        distortion_correction_mode="OFF",
        sensor_orientation_deg=90,
        timestamp_source="UNKNOWN",
    )
    scaled = scale_camera_intrinsics(cfg)
    cam = CameraModel(cfg)
    uv_in = np.array([[320.0, 240.0], [100.0, 80.0], [580.0, 410.0], [215.5, 365.25]])
    xy_d = cam.pixel_to_distorted_normalized(uv_in)
    xy_u = cam.undistort_normalized(xy_d)
    uv_rt = cam.normalized_to_pixel_distorted(xy_u)
    t_norm = normalize_camera_timestamp_ns(1_000_000_000, "UNKNOWN", 250_000_000)

    return {
        "spec_ref": "ADR-001 §4, ADR-002 §4",
        "atol": 1e-10,
        "rtol": 1e-9,
        "config": asdict(cfg),
        "clock_offset_boottime_minus_monotonic_ns": 250_000_000,
        "raw_cam_ts_ns": 1_000_000_000,
        "expected_normalized_ts_ns": t_norm,
        "expected_scaled_intrinsics": asdict(scaled),
        "uv_pixels_in": _arr_to_list(uv_in),
        "expected_xy_distorted": _arr_to_list(xy_d),
        "expected_xy_undistorted": _arr_to_list(xy_u),
        "expected_uv_roundtrip": _arr_to_list(uv_rt),
    }


def _build_so3_s2_section() -> dict[str, Any]:
    phis = np.array(
        [
            [0.0, 0.0, 0.0],
            [1e-8, -2e-8, 3e-8],
            [0.15, -0.25, 0.40],
            [math.pi - 5e-6, 0.0, 0.0],
            [0.0, math.pi * 0.6, -math.pi * 0.8],
        ],
        dtype=np.float64,
    )
    # Normalize the 4th vector to near pi explicitly.
    phis[3] = (math.pi - 5e-6) * np.array([0.6, -0.8, 0.0], dtype=np.float64)
    phis[4] = math.pi * np.array([0.0, 0.6, -0.8], dtype=np.float64)

    exp_mats = [exp_so3(p) for p in phis]
    log_vecs = [log_so3(r) for r in exp_mats]
    jr_mats = [right_jacobian_so3(p) for p in phis[:3]]
    jr_inv_mats = [right_jacobian_inv_so3(p) for p in phis[:3]]

    normals = np.array([[0.0, 0.0, 1.0], [0.95, 0.2, -0.24], [-0.3, 0.7, 0.64807406984]])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    omegas_2d = np.array([[0.05, -0.03], [1e-9, -2e-9], [-0.12, 0.09]], dtype=np.float64)
    bases = [s2_tangent_basis(n) for n in normals]
    exp_s2_out = [exp_s2(n, b @ w) for n, b, w in zip(normals, bases, omegas_2d, strict=True)]

    a_means = np.array([[0.0, 0.0, 9.80665], [1.2, -2.5, 9.4], [0.5, -0.4, -9.7]], dtype=np.float64)
    grav_rots = [gravity_aligned_rotation(a) for a in a_means]

    return {
        "spec_ref": "Proposal §1.1, §1.4, ADR-002 §4",
        "atol": 1e-10,
        "rtol": 1e-9,
        "phis": _arr_to_list(phis),
        "expected_exp_so3": [_arr_to_list(r) for r in exp_mats],
        "expected_log_of_exp": _arr_to_list(np.vstack(log_vecs)),
        "expected_jr": [_arr_to_list(j) for j in jr_mats],
        "expected_jr_inv": [_arr_to_list(j) for j in jr_inv_mats],
        "s2_normals": _arr_to_list(normals),
        "s2_xi": _arr_to_list(omegas_2d),
        "expected_s2_bases": [_arr_to_list(b) for b in bases],
        "expected_exp_s2": _arr_to_list(np.vstack(exp_s2_out)),
        "nominal_r_bc_by_deg": {
            str(deg): _arr_to_list(nominal_r_bc(deg)) for deg in (0, 90, 180, 270)
        },
        "gravity_a_means": _arr_to_list(a_means),
        "expected_gravity_aligned_rotations": [_arr_to_list(r) for r in grav_rots],
    }


def _build_imu_section() -> dict[str, Any]:
    cfg = ImuNoiseConfig()
    rng = np.random.default_rng(GOLDEN_SEED)
    t_i_ns = 1_000_000_000
    t_j_ns = 1_060_000_000

    # Asynchronous gyro (250 Hz -> 4 ms) and accel (shifted by 1.3 ms) spanning [t_i-8ms, t_j+8ms].
    gyro_times = [t_i_ns + k * 4_000_000 for k in range(-2, 18)]
    acc_times = [t_i_ns + k * 4_000_000 + 1_300_000 for k in range(-2, 18)]

    gyro_samples: list[RawImuSample] = []
    for t_ns in gyro_times:
        ts = (t_ns - t_i_ns) * 1e-9
        w = np.array(
            [0.35 * math.sin(9.0 * ts), -0.22 * math.cos(7.0 * ts), 0.48 * math.sin(5.0 * ts)]
        ) + rng.normal(0.0, 0.01, size=3)
        gyro_samples.append(RawImuSample(t_ns=t_ns, sensor_type="gyro", xyz=w))

    acc_samples: list[RawImuSample] = []
    for t_ns in acc_times:
        ts = (t_ns - t_i_ns) * 1e-9
        a = np.array(
            [0.8 * math.cos(6.0 * ts), -0.5 * math.sin(8.0 * ts), 9.81 + 0.4 * math.sin(4.0 * ts)]
        ) + rng.normal(0.0, 0.05, size=3)
        acc_samples.append(RawImuSample(t_ns=t_ns, sensor_type="acc", xyz=a))

    merged, valid = merge_and_clip_imu_samples(
        gyro_samples, acc_samples, t_i_ns, t_j_ns, max_gap_s=cfg.imu_max_gap_s
    )
    bg_bar = np.array([0.012, -0.008, 0.005], dtype=np.float64)
    ba_bar = np.array([-0.04, 0.03, -0.02], dtype=np.float64)

    preint_obj = ImuPreintegrator(cfg)
    preint = preint_obj.integrate(merged, bg_bar, ba_bar, cfg=cfg, imu_valid_in=valid)

    state_i = PoseState(
        rotation_wb=exp_so3(np.array([0.12, -0.08, 0.21], dtype=np.float64)),
        position_w_m=np.array([0.1, -0.2, 0.3], dtype=np.float64),
        velocity_w_m_s=np.array([0.25, -0.15, 0.05], dtype=np.float64),
        gyro_bias_rad_s=bg_bar + np.array([0.005, -0.004, 0.003], dtype=np.float64),
        acc_bias_m_s2=ba_bar + np.array([-0.02, 0.015, -0.01], dtype=np.float64),
    )
    state_j = PoseState(
        rotation_wb=state_i.rotation_wb @ preint.delta_r @ exp_so3(np.array([0.01, -0.02, 0.015])),
        position_w_m=state_i.position_w_m + np.array([0.02, -0.01, 0.005], dtype=np.float64),
        velocity_w_m_s=state_i.velocity_w_m_s + np.array([0.04, 0.02, -0.03], dtype=np.float64),
        gyro_bias_rad_s=state_i.gyro_bias_rad_s + np.array([0.001, -0.001, 0.0005]),
        acc_bias_m_s2=state_i.acc_bias_m_s2 + np.array([0.003, -0.002, 0.001]),
    )
    fac = evaluate_imu_residual_and_jacobians(state_i, state_j, preint, cfg.gravity_world_m_s2)

    return {
        "spec_ref": "Proposal §1.4, §1.7, Module B Spec §4",
        "atol": 1e-10,
        "rtol": 1e-9,
        "config": asdict(cfg),
        "t_i_ns": t_i_ns,
        "t_j_ns": t_j_ns,
        "gyro_samples": [{"t_ns": s.t_ns, "xyz": _arr_to_list(s.xyz)} for s in gyro_samples],
        "acc_samples": [{"t_ns": s.t_ns, "xyz": _arr_to_list(s.xyz)} for s in acc_samples],
        "bg_bar_rad_s": _arr_to_list(bg_bar),
        "ba_bar_m_s2": _arr_to_list(ba_bar),
        "expected_imu_valid": preint.imu_valid,
        "expected_num_steps": preint.num_steps,
        "expected_dt_ij_s": preint.dt_ij_s,
        "expected_delta_r": _arr_to_list(preint.delta_r),
        "expected_delta_v_m_s": _arr_to_list(preint.delta_v_m_s),
        "expected_delta_p_m": _arr_to_list(preint.delta_p_m),
        "expected_cov_15x15": _arr_to_list(preint.covariance_15x15),
        "expected_j_r_bg": _arr_to_list(preint.j_r_bg),
        "expected_j_v_bg": _arr_to_list(preint.j_v_bg),
        "expected_j_v_ba": _arr_to_list(preint.j_v_ba),
        "expected_j_p_bg": _arr_to_list(preint.j_p_bg),
        "expected_j_p_ba": _arr_to_list(preint.j_p_ba),
        "state_i": {
            "rotation_wb": _arr_to_list(state_i.rotation_wb),
            "position_w_m": _arr_to_list(state_i.position_w_m),
            "velocity_w_m_s": _arr_to_list(state_i.velocity_w_m_s),
            "gyro_bias_rad_s": _arr_to_list(state_i.gyro_bias_rad_s),
            "acc_bias_m_s2": _arr_to_list(state_i.acc_bias_m_s2),
        },
        "state_j": {
            "rotation_wb": _arr_to_list(state_j.rotation_wb),
            "position_w_m": _arr_to_list(state_j.position_w_m),
            "velocity_w_m_s": _arr_to_list(state_j.velocity_w_m_s),
            "gyro_bias_rad_s": _arr_to_list(state_j.gyro_bias_rad_s),
            "acc_bias_m_s2": _arr_to_list(state_j.acc_bias_m_s2),
        },
        "expected_factor_residual": _arr_to_list(fac.residual),
        "expected_factor_jacobians": {
            "j_phi_i": _arr_to_list(fac.j_phi_i),
            "j_p_i": _arr_to_list(fac.j_p_i),
            "j_v_i": _arr_to_list(fac.j_v_i),
            "j_bg_i": _arr_to_list(fac.j_bg_i),
            "j_ba_i": _arr_to_list(fac.j_ba_i),
            "j_phi_j": _arr_to_list(fac.j_phi_j),
            "j_p_j": _arr_to_list(fac.j_p_j),
            "j_v_j": _arr_to_list(fac.j_v_j),
            "j_bg_j": _arr_to_list(fac.j_bg_j),
            "j_ba_j": _arr_to_list(fac.j_ba_j),
        },
    }


def _build_vision_klt_section() -> dict[str, Any]:
    # 96x72 ensures L=2 (24x18) has safe interior for 15x15 (radius=7) windows.
    w, h = 96, 72
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    img_i = _synthetic_texture_value(xx, yy).astype(np.uint8)

    # Known small planar translation + brightness shift (+12% AE).
    shift_x, shift_y = 2.35, -1.65
    img_j = np.clip(
        np.rint(1.12 * _synthetic_texture_value(xx - shift_x, yy - shift_y)), 0.0, 255.0
    ).astype(np.uint8)

    klt_cfg = KltConfig(border_margin_px=8)
    pyr_i = build_image_pyramid(img_i, num_levels=3)
    pyr_j = build_image_pyramid(img_j, num_levels=3)
    ix_0, iy_0 = compute_gradients(pyr_i[0])

    query_pts = np.array([[48.0, 36.0], [36.0, 36.0], [58.0, 34.0]], dtype=np.float32)
    st_results: list[dict[str, Any]] = []
    for pt in query_pts:
        mat, lmin = compute_structure_tensor(ix_0, iy_0, float(pt[0]), float(pt[1]), radius=7)
        cov = compute_visual_covariance(lmin, 471.0, 471.0, klt_cfg.structure_tensor)
        st_results.append(
            {
                "uv_px": [float(pt[0]), float(pt[1])],
                "expected_M": _arr_to_list(mat),
                "expected_lambda_min": float(lmin),
                "expected_cov_2x2": _arr_to_list(cov) if cov is not None else None,
            }
        )

    init_j = query_pts + np.array([[2.0, -1.5], [2.0, -1.5], [2.0, -1.5]], dtype=np.float32)
    track_res = track_ic_klt_pyramid(
        pyr_i, pyr_j, query_pts, klt_cfg, init_pts_j=init_j, run_fb_check=True
    )

    # Derotated flow + alpha_z golden case (float64).
    u_bar_i = np.array(
        [
            [-0.25, -0.18],
            [0.25, -0.18],
            [-0.25, 0.18],
            [0.25, 0.18],
            [-0.10, 0.05],
            [0.12, -0.07],
            [0.0, 0.22],
            [0.30, 0.0],
        ],
        dtype=np.float64,
    )
    dt_ij = 0.033
    d_r_cj_ci = exp_so3(np.array([0.02, -0.03, 0.01], dtype=np.float64))
    alpha_true = np.array([0.08, -0.05, 0.25], dtype=np.float64)
    u_hom = np.hstack((u_bar_i, np.ones((u_bar_i.shape[0], 1), dtype=np.float64)))
    rot_hom = (d_r_cj_ci @ u_hom.T).T
    u_rot = rot_hom[:, 0:2] / rot_hom[:, 2:3]
    u_dot_true = np.column_stack(
        (
            -alpha_true[0] + u_bar_i[:, 0] * alpha_true[2],
            -alpha_true[1] + u_bar_i[:, 1] * alpha_true[2],
        )
    )
    u_bar_j = u_rot + u_dot_true * dt_ij
    # Perturb one point as an outlier to exercise Huber IRLS.
    u_bar_j[0] += np.array([0.015, -0.012], dtype=np.float64)
    flow_res = compute_derotated_flow_and_expansion(u_bar_i, u_bar_j, d_r_cj_ci, dt_ij, klt_cfg)

    return {
        "spec_ref": "Module B Spec §3.1, §3.2, §3.4, ADR-002 §2, §3",
        "float32_coord_atol_px": 1e-3,
        "float32_lambda_rtol": 1e-4,
        "float64_atol": 1e-10,
        "float64_rtol": 1e-9,
        "width_px": w,
        "height_px": h,
        "num_levels": 3,
        "window_radius_px": 7,
        "true_shift_px": [shift_x, shift_y],
        "ae_gain": 1.12,
        "image_i_u8": img_i.reshape(-1).tolist(),
        "image_j_u8": img_j.reshape(-1).tolist(),
        "expected_pyramid_shapes": [list(lvl.shape) for lvl in pyr_i],
        "expected_pyramid_sums": [float(np.sum(lvl, dtype=np.float64)) for lvl in pyr_i],
        "expected_pyramid_samples": [
            [float(lvl[0, 0]), float(lvl[lvl.shape[0] // 2, lvl.shape[1] // 2]), float(lvl[-1, -1])]
            for lvl in pyr_i
        ],
        "structure_tensor_fx_fy_px": [471.0, 471.0],
        "structure_tensor_cfg": asdict(klt_cfg.structure_tensor),
        "structure_tensor_queries": st_results,
        "klt_pts_i_px": _arr_to_list(query_pts),
        "klt_init_pts_j_px": _arr_to_list(init_j),
        "expected_klt_pts_j_px": _arr_to_list(track_res.pts_j_px),
        "expected_klt_valid_mask": track_res.valid_mask.tolist(),
        "expected_klt_fb_error_px": _arr_to_list(track_res.fb_error_px),
        "expected_klt_lambda_min": _arr_to_list(track_res.lambda_min),
        "derotated_flow": {
            "u_bar_i": _arr_to_list(u_bar_i),
            "u_bar_j": _arr_to_list(u_bar_j),
            "d_r_cj_ci": _arr_to_list(d_r_cj_ci),
            "dt_ij_s": dt_ij,
            "huber_iters": klt_cfg.flow_huber_iters,
            "huber_delta_rad_s": klt_cfg.flow_huber_delta_rad_s,
            "expected_alpha_x_s_inv": flow_res.alpha_x_s_inv,
            "expected_alpha_y_s_inv": flow_res.alpha_y_s_inv,
            "expected_alpha_z_s_inv": flow_res.alpha_z_s_inv,
            "expected_expansion_rate_s_inv": flow_res.expansion_rate_s_inv,
            "expected_z_dot_over_z_s_inv": flow_res.z_dot_over_z_s_inv,
            "expected_residual_flow_s_inv": _arr_to_list(flow_res.residual_flow_s_inv),
            "expected_valid": flow_res.valid,
        },
    }


def _build_homography_section() -> dict[str, Any]:
    r_bc = nominal_r_bc(90)
    p_bc = np.array([0.02, -0.015, 0.005], dtype=np.float64)
    r_i = exp_so3(np.array([0.08, -0.12, 0.05], dtype=np.float64))
    p_i = np.array([0.10, -0.05, 0.20], dtype=np.float64)
    r_j = r_i @ exp_so3(np.array([-0.05, 0.07, -0.03], dtype=np.float64))
    p_j = p_i + np.array([0.18, -0.09, -0.06], dtype=np.float64)

    r_ci = r_i @ r_bc
    n_true = r_ci @ np.array([0.15, -0.10, 0.9836157786], dtype=np.float64)
    n_true /= float(np.linalg.norm(n_true))
    d_true = float(np.dot(n_true, p_i + r_i @ p_bc) + 1.8)

    h_ji = compute_planar_homography(r_i, p_i, r_j, p_j, r_bc, p_bc, n_true, d_true)
    u_bar_i = np.array([0.12, -0.09, 1.0], dtype=np.float64)
    uv_bar_j = np.array([0.18, -0.14], dtype=np.float64)
    vis_eval = evaluate_visual_residual_and_jacobians(
        r_i, p_i, r_j, p_j, r_bc, p_bc, n_true, d_true, u_bar_i, uv_bar_j
    )

    inliers = np.array(
        [
            [-0.2, -0.15],
            [0.2, -0.15],
            [-0.2, 0.15],
            [0.2, 0.15],
            [0.0, 0.0],
            [0.1, -0.05],
        ],
        dtype=np.float64,
    )
    r_cj = r_j @ r_bc
    d_r_cj_ci = r_cj.T @ r_ci
    decomp = decompose_homography_malis_vargas(h_ji, inliers, d_r_cj_ci, InitializationConfig())

    return {
        "spec_ref": "Proposal §1.3, §1.7, ADR-002 §1, Module B Spec §3.3 & §5.1",
        "atol": 1e-10,
        "rtol": 1e-9,
        "r_bc": _arr_to_list(r_bc),
        "p_bc": _arr_to_list(p_bc),
        "r_i": _arr_to_list(r_i),
        "p_i": _arr_to_list(p_i),
        "r_j": _arr_to_list(r_j),
        "p_j": _arr_to_list(p_j),
        "normal_w": _arr_to_list(n_true),
        "d_m": d_true,
        "u_bar_i": _arr_to_list(u_bar_i),
        "uv_bar_j": _arr_to_list(uv_bar_j),
        "expected_H_ji": _arr_to_list(h_ji),
        "expected_visual_residual": _arr_to_list(vis_eval.residual),
        "expected_visual_jacobians": {
            "j_p_j": _arr_to_list(vis_eval.j_p_j),
            "j_phi_j": _arr_to_list(vis_eval.j_phi_j),
            "j_p_i": _arr_to_list(vis_eval.j_p_i),
            "j_phi_i": _arr_to_list(vis_eval.j_phi_i),
            "j_d": _arr_to_list(vis_eval.j_d),
            "j_xi_pi": _arr_to_list(vis_eval.j_xi_pi),
        },
        "svd_inliers_u_bar_i": _arr_to_list(inliers),
        "d_r_cj_ci_imu": _arr_to_list(d_r_cj_ci),
        "expected_svd_valid": decomp.valid,
        "expected_svd_r_cj_ci": _arr_to_list(decomp.r_cj_ci),
        "expected_svd_n_ci": _arr_to_list(decomp.n_ci),
        "expected_svd_t_over_d": _arr_to_list(decomp.t_over_d),
    }


# Serialize computed reference outputs, not input data or tolerance fields.
# Last-bit BLAS roundoff is smaller than this quantum and the existing golden
# comparison tolerance (1e-10 absolute for float64) is unchanged.
EXPECTED_DECIMAL_PLACES = 14


def canonicalize_expected_outputs(payload: dict[str, Any]) -> dict[str, Any]:
    """Use stable decimal precision for expected-output subtrees only."""

    def visit(value: Any, expected: bool) -> Any:
        if isinstance(value, dict):
            return {
                key: visit(child, expected or key.startswith("expected_"))
                for key, child in value.items()
            }
        if isinstance(value, list):
            return [visit(child, expected) for child in value]
        if expected and isinstance(value, float):
            rounded = round(value, EXPECTED_DECIMAL_PLACES)
            return 0.0 if rounded == 0.0 else rounded
        return value

    return {key: visit(value, key.startswith("expected_")) for key, value in payload.items()}


def build_module_b_golden_payload() -> dict[str, Any]:
    """Assemble full deterministic Module B golden vector payload."""
    return canonicalize_expected_outputs(
        {
            "schema_version": 1,
            "expected_decimal_places": EXPECTED_DECIMAL_PLACES,
            "seed": GOLDEN_SEED,
            "git_sha": _git_sha(),
            "spec_ref": (
                "docs/module_b_implementation_spec.md & "
                "docs/adr/ADR-002-plane-normal-and-vio-conventions.md"
            ),
            "camera_model": _build_camera_section(),
            "so3_s2": _build_so3_s2_section(),
            "imu_preintegration": _build_imu_section(),
            "vision_klt": _build_vision_klt_section(),
            "planar_homography": _build_homography_section(),
        }
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Export Module B golden vectors JSON.")
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("research/golden_vectors/module_b_vio_frontend.json"),
    )
    args = parser.parse_args()
    payload = build_module_b_golden_payload()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    # Compact serialization keeps image arrays well under the 500 KB golden-vector budget.
    args.out.write_text(
        json.dumps(payload, separators=(",", ":"), sort_keys=True) + "\n", encoding="utf-8"
    )
    print(f"Exported Module B golden vectors to {args.out} ({args.out.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
