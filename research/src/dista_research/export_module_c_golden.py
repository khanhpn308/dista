"""Export deterministic Module C (SWF Backend & Adaptive ESKF) golden vectors for C++17 tests."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dista_research.adaptive_eskf import AdaptiveEskf
from dista_research.chirp import speed_of_sound_mps
from dista_research.imu_preintegration import (
    ImuPreintegrationResult,
    ImuPreintegrator,
    MergedImuSample,
)
from dista_research.so3 import (
    exp_so3,
    gauge_invariant_distance_sigma,
    log_s2,
    parallel_transport_basis,
    parallel_transport_rotation,
    plane_boxminus,
    plane_boxplus,
    s2_tangent_basis,
    wall_distance_and_jacobian,
)
from dista_research.swf_acoustic_factor import (
    cauchy_loss_and_weight,
    compute_acoustic_variance_s2,
    evaluate_acoustic_factor,
    huber_loss_and_weight,
)
from dista_research.swf_backend import (
    SwfBackend,
    _AcousticLink,
    _ImuLink,
    _VisualLink,
    build_gauge_nullspace,
    gate_acoustic_candidates,
    marginalize_schur_fej,
)
from dista_research.swf_config import (
    AcousticCandidate,
    AcousticPacket,
    EskfConfig,
    EskfEstimate,
    KeyframeInput,
    PlaneState,
    PoseState,
    SwfConfig,
    VisualObservation,
)
from dista_research.swf_imu_factor import evaluate_imu_factor, rechain_imu_preintegration
from dista_research.swf_visual_factor import (
    compute_visual_covariance_norm,
    evaluate_visual_factor,
)
from dista_research.vio_config import ImuNoiseConfig

GOLDEN_SEED: int = 20261225
DEFAULT_RTOL: float = 1.0e-9
DEFAULT_ATOL: float = 1.0e-10
DEFAULT_SPEC_SECTION: str = (
    "docs/module_c_implementation_spec.md (§2, §3, §4.2, §5, §6, §8, §9.2) & "
    "docs/adr/ADR-002-plane-normal-and-vio-conventions.md"
)


def _git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def _arr(arr: NDArray[Any]) -> Any:
    return np.asarray(arr, dtype=np.float64).tolist()


def _serialize_pose(pose: PoseState) -> dict[str, Any]:
    return {
        "rotation_wb": _arr(pose.rotation_wb),
        "position_w_m": _arr(pose.position_w_m),
        "velocity_w_m_s": _arr(pose.velocity_w_m_s),
        "gyro_bias_rad_s": _arr(pose.gyro_bias_rad_s),
        "acc_bias_m_s2": _arr(pose.acc_bias_m_s2),
    }


def _serialize_plane(plane: PlaneState) -> dict[str, Any]:
    return {
        "normal_w": _arr(plane.normal_w),
        "basis_bn": _arr(plane.basis_bn),
        "d_m": float(plane.d_m),
    }


def _serialize_preint(preint: ImuPreintegrationResult) -> dict[str, Any]:
    return {
        "delta_r": _arr(preint.delta_r),
        "delta_v_m_s": _arr(preint.delta_v_m_s),
        "delta_p_m": _arr(preint.delta_p_m),
        "dt_ij_s": float(preint.dt_ij_s),
        "covariance_15x15": _arr(preint.covariance_15x15),
        "covariance_9x9": _arr(preint.covariance_9x9),
        "bg_bar_rad_s": _arr(preint.bg_bar_rad_s),
        "ba_bar_m_s2": _arr(preint.ba_bar_m_s2),
        "j_r_bg": _arr(preint.j_r_bg),
        "j_v_bg": _arr(preint.j_v_bg),
        "j_v_ba": _arr(preint.j_v_ba),
        "j_p_bg": _arr(preint.j_p_bg),
        "j_p_ba": _arr(preint.j_p_ba),
        "imu_valid": bool(preint.imu_valid),
        "num_steps": int(preint.num_steps),
    }


def _serialize_eskf_estimate(est: EskfEstimate, *, include_cov: bool = True) -> dict[str, Any]:
    out: dict[str, Any] = {
        "initialized": bool(est.initialized),
        "timestamp_boottime_ns": int(est.timestamp_boottime_ns),
        "state": _serialize_pose(est.state),
        "plane": _serialize_plane(est.plane),
        "dt_clock_s": float(est.dt_clock_s),
        "d_perp_m": float(est.d_perp_m),
        "sigma_d_m": float(est.sigma_d_m),
        "acoustic_accepted": bool(est.acoustic_accepted),
        "visual_inliers": int(est.visual_inliers),
        "clone_active": bool(est.clone_active),
    }
    if include_cov:
        out["covariance_19x19"] = _arr(est.covariance_19x19)
    return out


def _unit(vec: NDArray[np.float64]) -> NDArray[np.float64]:
    return vec / float(np.linalg.norm(vec))


def _build_manifold_and_pt_section() -> dict[str, Any]:
    # 1) log_s2: small, general, antipodal.
    n_base = _unit(np.array([0.15, -0.25, 0.95], dtype=np.float64))
    b_base = s2_tangent_basis(n_base)
    n_small = _unit(n_base + 5.0e-9 * b_base[:, 0])
    n_general = _unit(np.array([0.45, 0.35, 0.82], dtype=np.float64))
    n_anti = -n_base

    # 2) parallel_transport_rotation: general + antipodal.
    r_pt_gen = parallel_transport_rotation(n_base, n_general)
    r_pt_anti = parallel_transport_rotation(n_base, n_anti)

    # 3) parallel_transport_basis: general + multi-step transport.
    b_pt_gen = parallel_transport_basis(n_base, n_general, b_base)
    n_step1 = _unit(np.array([0.6, -0.1, 0.8], dtype=np.float64))
    n_step2 = _unit(np.array([0.2, 0.7, 0.68], dtype=np.float64))
    n_step3 = _unit(np.array([-0.3, 0.4, 0.86], dtype=np.float64))
    b_step1 = parallel_transport_basis(n_base, n_step1, b_base)
    b_step2 = parallel_transport_basis(n_step1, n_step2, b_step1)
    b_step3 = parallel_transport_basis(n_step2, n_step3, b_step2)

    # 4) plane_boxplus & plane_boxminus.
    d_base = 1.85
    dxi_in = np.array([0.12, -0.07], dtype=np.float64)
    dd_in = -0.18
    n_plus, b_plus, d_plus = plane_boxplus(n_base, b_base, d_base, dxi_in, dd_in)
    dxi_out, dd_out = plane_boxminus(n_base, b_base, d_base, n_plus, d_plus)

    # 5) wall_distance_and_jacobian.
    r_wb = exp_so3(np.array([0.08, -0.12, 0.21], dtype=np.float64))
    p_w = np.array([0.18, -0.11, 0.34], dtype=np.float64)
    p_bc = np.array([0.015, -0.022, 0.008], dtype=np.float64)
    d_perp, j_d_perp = wall_distance_and_jacobian(r_wb, p_w, p_bc, n_plus, b_plus, d_plus)

    # 6) gauge_invariant_distance_sigma with deterministic full 9x9 SPD matrix.
    rng = np.random.default_rng(GOLDEN_SEED)
    a_mat = rng.normal(0.0, 0.02, size=(9, 9))
    p_sub = a_mat @ a_mat.T + 1.0e-4 * np.eye(9, dtype=np.float64)
    p_sub = 0.5 * (p_sub + p_sub.T)
    sigma_d = gauge_invariant_distance_sigma(j_d_perp, p_sub)

    return {
        "log_s2": {
            "small": {
                "n_bar": _arr(n_base),
                "n_hat": _arr(n_small),
                "expected": _arr(log_s2(n_base, n_small)),
            },
            "general": {
                "n_bar": _arr(n_base),
                "n_hat": _arr(n_general),
                "expected": _arr(log_s2(n_base, n_general)),
            },
            "antipodal": {
                "n_bar": _arr(n_base),
                "n_hat": _arr(n_anti),
                "expected": _arr(log_s2(n_base, n_anti)),
            },
        },
        "parallel_transport_rotation": {
            "general": {
                "n_old": _arr(n_base),
                "n_new": _arr(n_general),
                "expected": _arr(r_pt_gen),
            },
            "antipodal": {
                "n_old": _arr(n_base),
                "n_new": _arr(n_anti),
                "expected": _arr(r_pt_anti),
            },
        },
        "parallel_transport_basis": {
            "general": {
                "n_old": _arr(n_base),
                "n_new": _arr(n_general),
                "b_old": _arr(b_base),
                "expected": _arr(b_pt_gen),
            },
            "multi_step": {
                "n_seq": [_arr(n_base), _arr(n_step1), _arr(n_step2), _arr(n_step3)],
                "b_init": _arr(b_base),
                "expected_b_steps": [_arr(b_step1), _arr(b_step2), _arr(b_step3)],
            },
        },
        "plane_boxplus": {
            "normal_w": _arr(n_base),
            "basis_bn": _arr(b_base),
            "d_m": d_base,
            "dxi_pi": _arr(dxi_in),
            "dd": dd_in,
            "expected_normal_w": _arr(n_plus),
            "expected_basis_bn": _arr(b_plus),
            "expected_d_m": float(d_plus),
        },
        "plane_boxminus": {
            "n_bar": _arr(n_base),
            "b_bar": _arr(b_base),
            "d_bar": d_base,
            "n_hat": _arr(n_plus),
            "d_hat": float(d_plus),
            "expected_dxi_pi": _arr(dxi_out),
            "expected_dd": float(dd_out),
        },
        "wall_distance_and_jacobian": {
            "r_wb": _arr(r_wb),
            "p_w": _arr(p_w),
            "p_bc": _arr(p_bc),
            "normal_w": _arr(n_plus),
            "basis_bn": _arr(b_plus),
            "d_m": float(d_plus),
            "expected_d_perp_m": float(d_perp),
            "expected_j_d_perp_1x9": _arr(j_d_perp),
        },
        "gauge_invariant_distance_sigma": {
            "j_d_perp_1x9": _arr(j_d_perp),
            "p_sub_9x9": _arr(p_sub),
            "expected_sigma_d_m": float(sigma_d),
        },
    }


def _make_sample_preint_segments() -> tuple[
    ImuNoiseConfig,
    ImuPreintegrationResult,
    ImuPreintegrationResult,
]:
    noise_cfg = ImuNoiseConfig()
    preint_engine = ImuPreintegrator(noise_cfg)
    samples_ab = [
        MergedImuSample(
            t_s=0.004 * i,
            gyro_rad_s=np.array(
                [0.12 + 0.03 * math.sin(0.5 * i), -0.08 + 0.02 * i, 0.15 - 0.01 * i],
                dtype=np.float64,
            ),
            acc_m_s2=np.array(
                [
                    0.25 - 0.04 * i,
                    -0.18 + 0.03 * math.cos(0.4 * i),
                    9.81 + 0.12 * math.sin(0.3 * i),
                ],
                dtype=np.float64,
            ),
        )
        for i in range(6)
    ]
    samples_bc = [
        MergedImuSample(
            t_s=0.004 * i,
            gyro_rad_s=np.array(
                [-0.07 + 0.02 * i, 0.14 - 0.025 * math.sin(0.6 * i), 0.09 + 0.015 * i],
                dtype=np.float64,
            ),
            acc_m_s2=np.array(
                [-0.22 + 0.05 * i, 0.31 - 0.02 * i, 9.75 + 0.08 * math.cos(0.5 * i)],
                dtype=np.float64,
            ),
        )
        for i in range(6)
    ]
    bg_ab = np.array([0.002, -0.001, 0.003], dtype=np.float64)
    ba_ab = np.array([0.02, -0.015, 0.01], dtype=np.float64)
    bg_bc = np.array([0.006, -0.003, 0.001], dtype=np.float64)
    ba_bc = np.array([0.035, -0.008, -0.005], dtype=np.float64)
    seg_ab = preint_engine.integrate(samples_ab, bg_bar=bg_ab, ba_bar=ba_ab)
    seg_bc = preint_engine.integrate(samples_bc, bg_bar=bg_bc, ba_bar=ba_bc)
    return noise_cfg, seg_ab, seg_bc


def _build_factors_jacobians_section() -> dict[str, Any]:
    cfg_exact = SwfConfig(
        has_ambient_temp_sensor=True,
        use_collocated_approx=False,
        p_bc_m=np.array([0.012, -0.018, 0.006], dtype=np.float64),
    )
    cfg_no_temp = SwfConfig(
        has_ambient_temp_sensor=False,
        use_collocated_approx=False,
        p_bc_m=np.array([0.012, -0.018, 0.006], dtype=np.float64),
    )
    cfg_colloc = SwfConfig(
        has_ambient_temp_sensor=True,
        use_collocated_approx=True,
        collocated_min_range_m=0.60,
        p_bc_m=np.array([0.012, -0.018, 0.006], dtype=np.float64),
    )

    # 1) Huber & Cauchy losses (inside and outside threshold).
    h_in_s, h_out_s, h_delta = 1.0, 4.0, cfg_exact.huber_delta
    c_in_s, c_out_s, c_delta = 1.5, 9.0, cfg_exact.cauchy_delta
    h_in_loss, h_in_w = huber_loss_and_weight(h_in_s, h_delta)
    h_out_loss, h_out_w = huber_loss_and_weight(h_out_s, h_delta)
    c_in_loss, c_in_w = cauchy_loss_and_weight(c_in_s, c_delta)
    c_out_loss, c_out_w = cauchy_loss_and_weight(c_out_s, c_delta)

    # 2) Acoustic variance cases.
    tau_test = 0.0092
    temp_test = 23.5
    var_cases = {
        "valid_no_temp": {
            "tau_echo_s": tau_test,
            "psr": 18.0,
            "is_unclipped": True,
            "temp_c": None,
            "has_ambient_temp_sensor": False,
            "expected_var_s2": compute_acoustic_variance_s2(
                tau_test, 18.0, True, None, cfg_no_temp
            ),
        },
        "valid_with_temp": {
            "tau_echo_s": tau_test,
            "psr": 18.0,
            "is_unclipped": True,
            "temp_c": temp_test,
            "has_ambient_temp_sensor": True,
            "expected_var_s2": compute_acoustic_variance_s2(
                tau_test, 18.0, True, temp_test, cfg_exact
            ),
        },
        "clipped_reject": {
            "tau_echo_s": tau_test,
            "psr": 18.0,
            "is_unclipped": False,
            "temp_c": temp_test,
            "has_ambient_temp_sensor": True,
            "expected_is_inf": math.isinf(
                compute_acoustic_variance_s2(tau_test, 18.0, False, temp_test, cfg_exact)
            ),
        },
        "low_psr_reject": {
            "tau_echo_s": tau_test,
            "psr": 4.2,
            "is_unclipped": True,
            "temp_c": temp_test,
            "has_ambient_temp_sensor": True,
            "expected_is_inf": math.isinf(
                compute_acoustic_variance_s2(tau_test, 4.2, True, temp_test, cfg_exact)
            ),
        },
    }

    # 3) Acoustic exact, collocated, and FEJ.
    state_k = PoseState(
        rotation_wb=exp_so3(np.array([0.05, -0.09, 0.14], dtype=np.float64)),
        position_w_m=np.array([0.12, -0.08, 0.25], dtype=np.float64),
        velocity_w_m_s=np.array([0.22, -0.15, 0.31], dtype=np.float64),
        gyro_bias_rad_s=np.array([0.004, -0.003, 0.002], dtype=np.float64),
        acc_bias_m_s2=np.array([0.03, -0.02, 0.01], dtype=np.float64),
    )
    n0 = _unit(np.array([0.08, -0.11, 0.99], dtype=np.float64))
    b0 = s2_tangent_basis(n0)
    plane_n0, plane_b0, plane_d0 = plane_boxplus(
        n0, b0, 1.95, np.array([0.09, -0.05], dtype=np.float64), 0.04
    )
    plane_cur = PlaneState(normal_w=plane_n0, basis_bn=plane_b0, d_m=plane_d0)
    dt_ak_s = 0.032
    dt_clock_s = -0.007
    gyro_meas = np.array([0.35, -0.22, 0.18], dtype=np.float64)
    tau_meas = 0.00985

    acou_exact = evaluate_acoustic_factor(
        state_k, plane_cur, dt_clock_s, tau_meas, dt_ak_s, gyro_meas, temp_test, cfg_exact
    )
    acou_colloc = evaluate_acoustic_factor(
        state_k, plane_cur, dt_clock_s, tau_meas, dt_ak_s, gyro_meas, temp_test, cfg_colloc
    )

    fej_state_k = PoseState(
        rotation_wb=state_k.rotation_wb @ exp_so3(np.array([-0.03, 0.04, -0.02], dtype=np.float64)),
        position_w_m=state_k.position_w_m + np.array([0.02, -0.03, 0.015], dtype=np.float64),
        velocity_w_m_s=state_k.velocity_w_m_s + np.array([-0.04, 0.02, -0.03], dtype=np.float64),
        gyro_bias_rad_s=state_k.gyro_bias_rad_s
        + np.array([0.002, 0.001, -0.003], dtype=np.float64),
        acc_bias_m_s2=state_k.acc_bias_m_s2 + np.array([-0.01, 0.02, -0.005], dtype=np.float64),
    )
    fej_n, fej_b, fej_d = plane_boxplus(
        plane_cur.normal_w,
        plane_cur.basis_bn,
        plane_cur.d_m,
        np.array([-0.05, 0.04], dtype=np.float64),
        -0.06,
    )
    fej_plane = PlaneState(normal_w=fej_n, basis_bn=fej_b, d_m=fej_d)
    fej_dt_clock_s = -0.002
    acou_fej = evaluate_acoustic_factor(
        state_k,
        plane_cur,
        dt_clock_s,
        tau_meas,
        dt_ak_s,
        gyro_meas,
        temp_test,
        cfg_exact,
        fej_state_k=fej_state_k,
        fej_plane=fej_plane,
        fej_dt_clock_s=fej_dt_clock_s,
    )

    def _pack_acou(ev: Any) -> dict[str, Any]:
        return {
            "valid": bool(ev.valid),
            "residual": float(ev.residual),
            "tau_pred_s": float(ev.tau_pred_s),
            "j_phi_k": _arr(ev.j_phi_k),
            "j_p_k": _arr(ev.j_p_k),
            "j_v_k": _arr(ev.j_v_k),
            "j_bg_k": _arr(ev.j_bg_k),
            "j_xi_pi": _arr(ev.j_xi_pi),
            "j_d": _arr(ev.j_d),
            "j_dt": _arr(ev.j_dt),
        }

    # 4) Visual normalized covariance.
    cov_valid = compute_visual_covariance_norm(42000.0, 471.0, 472.5, cfg_exact)
    cov_reject = compute_visual_covariance_norm(1200.0, 471.0, 472.5, cfg_exact)
    assert cov_valid is not None

    # 5) Visual factor with parallel-transported non-canonical basis_bn.
    vis_cfg = SwfConfig(
        r_bc=np.eye(3, dtype=np.float64),
        p_bc_m=np.array([0.012, -0.018, 0.006], dtype=np.float64),
    )
    state_i = PoseState(
        rotation_wb=exp_so3(np.array([0.03, -0.06, 0.09], dtype=np.float64)),
        position_w_m=np.array([0.0, 0.0, 0.0], dtype=np.float64),
        velocity_w_m_s=np.zeros(3, dtype=np.float64),
        gyro_bias_rad_s=np.zeros(3, dtype=np.float64),
        acc_bias_m_s2=np.zeros(3, dtype=np.float64),
    )
    state_j = PoseState(
        rotation_wb=exp_so3(np.array([-0.04, 0.07, -0.05], dtype=np.float64)),
        position_w_m=np.array([0.14, -0.09, 0.11], dtype=np.float64),
        velocity_w_m_s=np.zeros(3, dtype=np.float64),
        gyro_bias_rad_s=np.zeros(3, dtype=np.float64),
        acc_bias_m_s2=np.zeros(3, dtype=np.float64),
    )
    n_vis_init = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    b_vis_init = s2_tangent_basis(n_vis_init)
    n_vis_1, b_vis_1, d_vis_1 = plane_boxplus(
        n_vis_init, b_vis_init, 2.0, np.array([0.15, 0.11], dtype=np.float64), 0.10
    )
    n_vis_2, b_vis_2, d_vis_2 = plane_boxplus(
        n_vis_1, b_vis_1, d_vis_1, np.array([-0.06, 0.09], dtype=np.float64), -0.05
    )
    plane_vis = PlaneState(normal_w=n_vis_2, basis_bn=b_vis_2, d_m=d_vis_2)
    u_bar_i = np.array([0.16, -0.11], dtype=np.float64)
    uv_bar_j = np.array([0.09, -0.06], dtype=np.float64)
    vis_ev = evaluate_visual_factor(state_i, state_j, plane_vis, u_bar_i, uv_bar_j, vis_cfg)

    # Cheirality rejects: grazing ray and behind-camera.
    plane_grazing = PlaneState(
        normal_w=np.array([1.0, 0.0, 0.0], dtype=np.float64),
        basis_bn=s2_tangent_basis(np.array([1.0, 0.0, 0.0], dtype=np.float64)),
        d_m=1.0,
    )
    state_id = PoseState(
        rotation_wb=np.eye(3, dtype=np.float64),
        position_w_m=np.zeros(3, dtype=np.float64),
        velocity_w_m_s=np.zeros(3, dtype=np.float64),
        gyro_bias_rad_s=np.zeros(3, dtype=np.float64),
        acc_bias_m_s2=np.zeros(3, dtype=np.float64),
    )
    vis_grazing = evaluate_visual_factor(
        state_id,
        state_id,
        plane_grazing,
        np.array([0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0], dtype=np.float64),
        vis_cfg,
    )
    plane_behind = PlaneState(
        normal_w=np.array([0.0, 0.0, 1.0], dtype=np.float64),
        basis_bn=s2_tangent_basis(np.array([0.0, 0.0, 1.0], dtype=np.float64)),
        d_m=-1.5,
    )
    vis_behind = evaluate_visual_factor(
        state_id,
        state_id,
        plane_behind,
        np.array([0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0], dtype=np.float64),
        vis_cfg,
    )

    # 6) IMU factor with FEJ + IMU rechain.
    noise_cfg, seg_ab, seg_bc = _make_sample_preint_segments()
    g_w = noise_cfg.gravity_world_m_s2
    imu_state_i = state_k
    imu_state_j = PoseState(
        rotation_wb=state_k.rotation_wb @ seg_ab.delta_r @ exp_so3(np.array([0.01, -0.02, 0.015])),
        position_w_m=state_k.position_w_m + np.array([0.03, 0.01, -0.02], dtype=np.float64),
        velocity_w_m_s=state_k.velocity_w_m_s + np.array([0.05, -0.02, 0.01], dtype=np.float64),
        gyro_bias_rad_s=state_k.gyro_bias_rad_s + np.array([0.001, -0.001, 0.002]),
        acc_bias_m_s2=state_k.acc_bias_m_s2 + np.array([-0.005, 0.004, -0.002]),
    )
    imu_fej_j = PoseState(
        rotation_wb=imu_state_j.rotation_wb @ exp_so3(np.array([-0.02, 0.015, -0.01])),
        position_w_m=imu_state_j.position_w_m + np.array([-0.01, 0.02, 0.015]),
        velocity_w_m_s=imu_state_j.velocity_w_m_s + np.array([-0.02, 0.01, -0.015]),
        gyro_bias_rad_s=imu_state_j.gyro_bias_rad_s + np.array([0.002, 0.001, -0.001]),
        acc_bias_m_s2=imu_state_j.acc_bias_m_s2 + np.array([0.008, -0.006, 0.003]),
    )
    imu_ev = evaluate_imu_factor(
        imu_state_i,
        imu_state_j,
        seg_ab,
        g_w,
        fej_state_i=fej_state_k,
        fej_state_j=imu_fej_j,
    )
    seg_ac = rechain_imu_preintegration(seg_ab, seg_bc, noise_cfg)

    return {
        "huber_cauchy": {
            "huber_delta": h_delta,
            "cauchy_delta": c_delta,
            "huber_inside": {"sq_norm": h_in_s, "loss": h_in_loss, "weight": h_in_w},
            "huber_outside": {"sq_norm": h_out_s, "loss": h_out_loss, "weight": h_out_w},
            "cauchy_inside": {"sq_norm": c_in_s, "loss": c_in_loss, "weight": c_in_w},
            "cauchy_outside": {"sq_norm": c_out_s, "loss": c_out_loss, "weight": c_out_w},
        },
        "acoustic_variance": var_cases,
        "acoustic_exact": {
            "state_k": _serialize_pose(state_k),
            "plane": _serialize_plane(plane_cur),
            "p_bs_m": _arr(cfg_exact.p_bs_m),
            "p_bm_m": _arr(cfg_exact.p_bm_m),
            "dt_clock_s": dt_clock_s,
            "tau_echo_s": tau_meas,
            "dt_ak_s": dt_ak_s,
            "gyro_meas_rad_s": _arr(gyro_meas),
            "temp_c": temp_test,
            "expected": _pack_acou(acou_exact),
        },
        "acoustic_collocated": {
            "use_collocated_approx": True,
            "collocated_min_range_m": cfg_colloc.collocated_min_range_m,
            "p_ba_m": _arr(cfg_colloc.p_ba_m),
            "expected": _pack_acou(acou_colloc),
        },
        "acoustic_fej": {
            "fej_state_k": _serialize_pose(fej_state_k),
            "fej_plane": _serialize_plane(fej_plane),
            "fej_dt_clock_s": fej_dt_clock_s,
            "expected": _pack_acou(acou_fej),
        },
        "visual_norm_cov": {
            "fx_px": 471.0,
            "fy_px": 472.5,
            "sigma_px": cfg_exact.sigma_px,
            "lambda_0": cfg_exact.lambda_0,
            "lambda_th": cfg_exact.lambda_th,
            "valid": {
                "lambda_min": 42000.0,
                "expected_cov_2x2": _arr(cov_valid),
            },
            "below_lambda_th_reject": {
                "lambda_min": 1200.0,
                "expected_is_none": cov_reject is None,
            },
        },
        "visual_factor": {
            "r_bc": _arr(vis_cfg.r_bc),
            "p_bc_m": _arr(vis_cfg.p_bc_m),
            "state_i": _serialize_pose(state_i),
            "state_j": _serialize_pose(state_j),
            "plane": _serialize_plane(plane_vis),
            "u_bar_i": _arr(u_bar_i),
            "uv_bar_j": _arr(uv_bar_j),
            "expected": {
                "valid": bool(vis_ev.valid),
                "residual": _arr(vis_ev.residual),
                "z_i_m": float(vis_ev.z_i_m),
                "p_cj_z_m": float(vis_ev.p_cj_z_m),
                "j_phi_i": _arr(vis_ev.j_phi_i),
                "j_p_i": _arr(vis_ev.j_p_i),
                "j_phi_j": _arr(vis_ev.j_phi_j),
                "j_p_j": _arr(vis_ev.j_p_j),
                "j_xi_pi": _arr(vis_ev.j_xi_pi),
                "j_d": _arr(vis_ev.j_d),
            },
        },
        "visual_cheirality_reject": {
            "grazing_ray_valid": bool(vis_grazing.valid),
            "behind_camera_valid": bool(vis_behind.valid),
        },
        "imu_factor_fej": {
            "gravity_w": _arr(g_w),
            "state_i": _serialize_pose(imu_state_i),
            "state_j": _serialize_pose(imu_state_j),
            "fej_state_i": _serialize_pose(fej_state_k),
            "fej_state_j": _serialize_pose(imu_fej_j),
            "preint": _serialize_preint(seg_ab),
            "expected": {
                "residual": _arr(imu_ev.residual),
                "j_phi_i": _arr(imu_ev.j_phi_i),
                "j_p_i": _arr(imu_ev.j_p_i),
                "j_v_i": _arr(imu_ev.j_v_i),
                "j_bg_i": _arr(imu_ev.j_bg_i),
                "j_ba_i": _arr(imu_ev.j_ba_i),
                "j_phi_j": _arr(imu_ev.j_phi_j),
                "j_p_j": _arr(imu_ev.j_p_j),
                "j_v_j": _arr(imu_ev.j_v_j),
                "j_bg_j": _arr(imu_ev.j_bg_j),
                "j_ba_j": _arr(imu_ev.j_ba_j),
            },
        },
        "imu_rechain": {
            "preint_ab": _serialize_preint(seg_ab),
            "preint_bc": _serialize_preint(seg_bc),
            "expected_ac": _serialize_preint(seg_ac),
        },
    }


def _build_adaptive_eskf_section() -> dict[str, Any]:
    swf_cfg = SwfConfig(
        has_ambient_temp_sensor=True,
        r_bc=np.eye(3, dtype=np.float64),
        p_bc_m=np.array([0.01, -0.015, 0.005], dtype=np.float64),
    )
    eskf_cfg = EskfConfig(swf=swf_cfg)
    eskf = AdaptiveEskf(eskf_cfg)

    init_state = PoseState(
        rotation_wb=exp_so3(np.array([0.02, -0.03, 0.05], dtype=np.float64)),
        position_w_m=np.array([0.0, 0.0, 0.0], dtype=np.float64),
        velocity_w_m_s=np.array([0.15, -0.08, 0.20], dtype=np.float64),
        gyro_bias_rad_s=np.array([0.001, -0.002, 0.001], dtype=np.float64),
        acc_bias_m_s2=np.array([0.01, -0.01, 0.005], dtype=np.float64),
    )
    n_init = _unit(np.array([0.05, -0.04, 0.998], dtype=np.float64))
    init_plane = PlaneState(normal_w=n_init, basis_bn=s2_tangent_basis(n_init), d_m=2.0)
    t0_ns = 1_000_000_000
    snap_init = eskf.initialize(init_state, init_plane, t0_ns, init_dt_clock_s=0.002)

    gyro_1 = np.array([0.08, -0.05, 0.04], dtype=np.float64)
    acc_1 = np.array([0.20, -0.10, 9.95], dtype=np.float64)
    gyro_2 = np.array([0.06, -0.03, 0.07], dtype=np.float64)
    acc_2 = np.array([0.15, -0.06, 9.88], dtype=np.float64)
    dt_step_s = 0.010
    eskf.predict_from_imu_sample(gyro_1, acc_1, dt_step_s)
    eskf.predict_from_imu_sample(gyro_2, acc_2, dt_step_s)

    _, seg_ab, _ = _make_sample_preint_segments()
    eskf.predict_from_preintegration(seg_ab)
    eskf.clone_pose()
    clone_pose_snapshot = eskf.current_estimate()

    gyro_3 = np.array([-0.04, 0.09, -0.02], dtype=np.float64)
    acc_3 = np.array([0.45, -0.30, 10.10], dtype=np.float64)
    dt_clone_s = 0.080
    eskf.predict_from_imu_sample(gyro_3, acc_3, dt_clone_s)
    snap_pre_vis = eskf.current_estimate()

    # Create 4 planar wall points seen by clone pose and current pose.
    wall_pts_w = np.array(
        [
            [-0.35, -0.25, 2.0],
            [0.35, -0.20, 2.0],
            [-0.25, 0.30, 2.0],
            [0.30, 0.25, 2.0],
        ],
        dtype=np.float64,
    )
    # Reproject onto true plane n_init^T x = 2.0 along z.
    wall_pts_w[:, 2] = (
        init_plane.d_m
        - init_plane.normal_w[0] * wall_pts_w[:, 0]
        - init_plane.normal_w[1] * wall_pts_w[:, 1]
    ) / init_plane.normal_w[2]

    def _proj(pt_w: NDArray[np.float64], pose: PoseState) -> NDArray[np.float64]:
        r_wc = pose.rotation_wb @ swf_cfg.r_bc
        p_wc = pose.position_w_m + pose.rotation_wb @ swf_cfg.p_bc_m
        pc = r_wc.T @ (pt_w - p_wc)
        return np.array([float(pc[0] / pc[2]), float(pc[1] / pc[2])], dtype=np.float64)

    offsets = np.array(
        [
            [0.0020, -0.0015],
            [-0.0018, 0.0022],
            [0.0012, 0.0014],
            [-0.0030, -0.0010],
        ],
        dtype=np.float64,
    )
    vis_obs = tuple(
        VisualObservation(
            track_id=idx,
            u_bar_i=_proj(wall_pts_w[idx], clone_pose_snapshot.state),
            u_bar_j=_proj(wall_pts_w[idx], snap_pre_vis.state) + offsets[idx],
            lambda_min=45000.0,
            fx_px=471.0,
            fy_px=471.0,
        )
        for idx in range(wall_pts_w.shape[0])
    )
    vis_inliers = eskf.update_visual(vis_obs)
    snap_post_vis = eskf.current_estimate()
    eskf.marginalize_clone()

    # Build a valid acoustic packet slightly perturbed from predicted delay so Cauchy IRLS engages.
    temp_c = 25.0
    c_mps = speed_of_sound_mps(temp_c)
    dt_ak_s = 0.015
    ev_nom = evaluate_acoustic_factor(
        snap_post_vis.state,
        snap_post_vis.plane,
        snap_post_vis.dt_clock_s,
        0.010,
        dt_ak_s,
        gyro_3,
        temp_c,
        swf_cfg,
    )
    tau_echo = ev_nom.tau_pred_s + 2.8e-5
    vr_pred = float(np.dot(snap_post_vis.plane.normal_w, snap_post_vis.state.velocity_w_m_s))
    acou_pkt = AcousticPacket(
        timestamp_boottime_ns=snap_post_vis.timestamp_boottime_ns + round(dt_ak_s * 1e9),
        is_unclipped=True,
        temperature_c=temp_c,
        candidates=(
            AcousticCandidate(tau_echo_s=tau_echo, psr=22.0, radial_vel_mps=vr_pred + 0.02),
            AcousticCandidate(
                tau_echo_s=tau_echo + 0.004,
                psr=11.0,
                radial_vel_mps=vr_pred - 0.6,
            ),
        ),
    )
    acou_accepted = eskf.update_acoustic(acou_pkt, dt_ak_s, gyro_3)
    snap_post_acou = eskf.current_estimate()
    _ = c_mps

    return {
        "r_bc": _arr(swf_cfg.r_bc),
        "p_bc_m": _arr(swf_cfg.p_bc_m),
        "init_state": _serialize_pose(init_state),
        "init_plane": _serialize_plane(init_plane),
        "init_t_ns": t0_ns,
        "init_dt_clock_s": 0.002,
        "imu_steps": [
            {"gyro_rad_s": _arr(gyro_1), "acc_m_s2": _arr(acc_1), "dt_s": dt_step_s},
            {"gyro_rad_s": _arr(gyro_2), "acc_m_s2": _arr(acc_2), "dt_s": dt_step_s},
        ],
        "preint_segment": _serialize_preint(seg_ab),
        "clone_predict_step": {
            "gyro_rad_s": _arr(gyro_3),
            "acc_m_s2": _arr(acc_3),
            "dt_s": dt_clone_s,
        },
        "visual_observations": [
            {
                "track_id": obs.track_id,
                "u_bar_i": _arr(obs.u_bar_i),
                "u_bar_j": _arr(obs.u_bar_j),
                "lambda_min": float(obs.lambda_min),
                "fx_px": float(obs.fx_px),
                "fy_px": float(obs.fy_px),
            }
            for obs in vis_obs
        ],
        "acoustic_packet": {
            "timestamp_boottime_ns": int(acou_pkt.timestamp_boottime_ns),
            "is_unclipped": bool(acou_pkt.is_unclipped),
            "temperature_c": acou_pkt.temperature_c,
            "dt_ak_s": dt_ak_s,
            "gyro_meas_rad_s": _arr(gyro_3),
            "candidates": [
                {
                    "tau_echo_s": float(c.tau_echo_s),
                    "psr": float(c.psr),
                    "radial_vel_mps": float(c.radial_vel_mps),
                }
                for c in acou_pkt.candidates
            ],
        },
        "snapshots": {
            "after_init": _serialize_eskf_estimate(snap_init, include_cov=True),
            "after_clone_pose": _serialize_eskf_estimate(clone_pose_snapshot, include_cov=False),
            "before_visual_update": _serialize_eskf_estimate(snap_pre_vis, include_cov=False),
            "after_visual_update": _serialize_eskf_estimate(snap_post_vis, include_cov=True),
            "after_acoustic_update": _serialize_eskf_estimate(snap_post_acou, include_cov=True),
        },
        "expected_visual_inliers": int(vis_inliers),
        "expected_acoustic_accepted": bool(acou_accepted),
    }


def _serialize_swf_estimate(est: Any) -> dict[str, Any]:
    return {
        "initialized": bool(est.initialized),
        "timestamp_boottime_ns": int(est.timestamp_boottime_ns),
        "state": _serialize_pose(est.state),
        "plane": _serialize_plane(est.plane),
        "dt_clock_s": float(est.dt_clock_s),
        "d_perp_m": float(est.d_perp_m),
        "sigma_d_m": float(est.sigma_d_m),
        "distance_valid": bool(est.distance_valid),
        "chi2_dof": float(est.chi2_dof),
        "num_lm_iters": int(est.num_lm_iters),
        "acoustic_accepted": bool(est.acoustic_accepted),
        "visual_inliers": int(est.visual_inliers),
        "margin_strategy": str(est.margin_strategy),
        "reset_triggered": bool(est.reset_triggered),
        "reset_reason": str(est.reset_reason),
        "window_len": int(est.window_len),
    }


_KeyframeTuple = tuple[
    int,
    int,
    PoseState,
    ImuPreintegrationResult,
    tuple[VisualObservation, ...],
    AcousticPacket,
    NDArray[np.float64],
]


def _build_3kf_swf_inputs() -> tuple[
    SwfConfig,
    PoseState,
    PlaneState,
    int,
    list[_KeyframeTuple],
]:
    swf_cfg = SwfConfig(
        window_size=4,
        has_ambient_temp_sensor=True,
        r_bc=np.eye(3, dtype=np.float64),
        p_bc_m=np.array([0.01, -0.015, 0.005], dtype=np.float64),
        lm_max_iters=4,
    )
    n0 = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    plane0 = PlaneState(normal_w=n0, basis_bn=s2_tangent_basis(n0), d_m=2.0)
    t0_ns = 2_000_000_000

    noise_cfg = ImuNoiseConfig()
    g_w = noise_cfg.gravity_world_m_s2
    preint_engine = ImuPreintegrator(noise_cfg)
    samples_01 = [
        MergedImuSample(
            t_s=0.010 * i,
            gyro_rad_s=np.array(
                [0.20 + 0.05 * math.sin(0.4 * i), -0.15 + 0.04 * i, 0.12 - 0.02 * i],
                dtype=np.float64,
            ),
            acc_m_s2=np.array(
                [1.8 - 0.15 * i, -1.2 + 0.1 * i, 10.6 + 0.2 * math.cos(0.3 * i)],
                dtype=np.float64,
            ),
        )
        for i in range(11)
    ]
    samples_12 = [
        MergedImuSample(
            t_s=0.010 * i,
            gyro_rad_s=np.array(
                [-0.18 + 0.03 * i, 0.22 - 0.04 * math.sin(0.5 * i), 0.10 + 0.02 * i],
                dtype=np.float64,
            ),
            acc_m_s2=np.array(
                [-1.4 + 0.12 * i, 1.5 - 0.1 * i, 9.2 - 0.15 * math.sin(0.4 * i)],
                dtype=np.float64,
            ),
        )
        for i in range(11)
    ]
    bg0 = np.array([0.002, -0.001, 0.003], dtype=np.float64)
    ba0 = np.array([0.02, -0.015, 0.01], dtype=np.float64)
    seg_01 = preint_engine.integrate(samples_01, bg_bar=bg0, ba_bar=ba0)
    seg_12 = preint_engine.integrate(samples_12, bg_bar=bg0, ba_bar=ba0)

    def _propagate_pose(prev: PoseState, seg: ImuPreintegrationResult) -> PoseState:
        dt = float(seg.dt_ij_s)
        dbg = prev.gyro_bias_rad_s - seg.bg_bar_rad_s
        dba = prev.acc_bias_m_s2 - seg.ba_bar_m_s2
        dr = seg.delta_r @ exp_so3(seg.j_r_bg @ dbg)
        dv = seg.delta_v_m_s + seg.j_v_bg @ dbg + seg.j_v_ba @ dba
        dp = seg.delta_p_m + seg.j_p_bg @ dbg + seg.j_p_ba @ dba
        r_i = prev.rotation_wb
        return PoseState(
            rotation_wb=r_i @ dr,
            position_w_m=(
                prev.position_w_m + prev.velocity_w_m_s * dt + 0.5 * g_w * dt * dt + r_i @ dp
            ),
            velocity_w_m_s=prev.velocity_w_m_s + g_w * dt + r_i @ dv,
            gyro_bias_rad_s=prev.gyro_bias_rad_s.copy(),
            acc_bias_m_s2=prev.acc_bias_m_s2.copy(),
        )

    # Ground-truth poses physically consistent with IMU preintegration segments seg_01, seg_12.
    pose0 = PoseState(
        rotation_wb=np.eye(3, dtype=np.float64),
        position_w_m=np.zeros(3, dtype=np.float64),
        velocity_w_m_s=np.array([0.80, -0.55, 0.45], dtype=np.float64),
        gyro_bias_rad_s=seg_01.bg_bar_rad_s.copy(),
        acc_bias_m_s2=seg_01.ba_bar_m_s2.copy(),
    )
    pose1 = _propagate_pose(pose0, seg_01)
    pose2 = _propagate_pose(pose1, seg_12)

    wall_pts = np.array(
        [
            [-0.4, -0.3, 2.0],
            [0.4, -0.3, 2.0],
            [-0.4, 0.3, 2.0],
            [0.4, 0.3, 2.0],
        ],
        dtype=np.float64,
    )

    def _proj(pt_w: NDArray[np.float64], pose: PoseState) -> NDArray[np.float64]:
        r_wc = pose.rotation_wb @ swf_cfg.r_bc
        p_wc = pose.position_w_m + pose.rotation_wb @ swf_cfg.p_bc_m
        pc = r_wc.T @ (pt_w - p_wc)
        return np.array([float(pc[0] / pc[2]), float(pc[1] / pc[2])], dtype=np.float64)

    def _make_acou_pkt(
        pose: PoseState,
        t_ns: int,
        gyro_m: NDArray[np.float64],
        tau_bias_s: float = 0.0,
    ) -> AcousticPacket:
        ev = evaluate_acoustic_factor(pose, plane0, 0.0, 0.010, 0.0, gyro_m, 25.0, swf_cfg)
        vr = float(np.dot(plane0.normal_w, pose.velocity_w_m_s))
        return AcousticPacket(
            timestamp_boottime_ns=t_ns,
            is_unclipped=True,
            temperature_c=25.0,
            candidates=(
                AcousticCandidate(
                    tau_echo_s=ev.tau_pred_s + tau_bias_s,
                    psr=24.0,
                    radial_vel_mps=vr,
                ),
            ),
        )

    dt_ns = round(seg_01.dt_ij_s * 1.0e9)
    gyro_1 = np.array([0.08, -0.05, 0.04], dtype=np.float64)
    gyro_2 = np.array([0.05, -0.02, 0.06], dtype=np.float64)
    vis_01 = tuple(
        VisualObservation(
            track_id=i,
            u_bar_i=_proj(wall_pts[i], pose0),
            u_bar_j=_proj(wall_pts[i], pose1),
            lambda_min=48000.0,
            fx_px=471.0,
            fy_px=471.0,
        )
        for i in range(wall_pts.shape[0])
    )
    vis_12 = tuple(
        VisualObservation(
            track_id=i,
            u_bar_i=_proj(wall_pts[i], pose1),
            u_bar_j=_proj(wall_pts[i], pose2),
            lambda_min=48000.0,
            fx_px=471.0,
            fy_px=471.0,
        )
        for i in range(wall_pts.shape[0])
    )
    pkt_1 = _make_acou_pkt(pose1, t0_ns + dt_ns, gyro_1, tau_bias_s=1.2e-5)
    pkt_2 = _make_acou_pkt(pose2, t0_ns + 2 * dt_ns, gyro_2, tau_bias_s=-0.8e-5)

    steps = [
        (1, t0_ns + dt_ns, pose1, seg_01, vis_01, pkt_1, gyro_1),
        (2, t0_ns + 2 * dt_ns, pose2, seg_12, vis_12, pkt_2, gyro_2),
    ]
    return swf_cfg, pose0, plane0, t0_ns, steps


def _build_swf_lm_and_schur_fej_section() -> dict[str, Any]:
    swf_cfg, pose0, plane0, t0_ns, steps = _build_3kf_swf_inputs()
    gyro_1 = steps[0][6]

    # 1) Unanchored 3-keyframe Hessian (49x49) from IMU + visual + 3 acoustic factors
    #    plus weak non-gauge bias prior (1.0 * I_6 on (bg, ba) for k=0..2, orthogonal to
    #    the exact 4D SE(3) translation+yaw gauge nullspace; D-12) -> Schur FEJ (m_dim=15).
    noise_cfg = ImuNoiseConfig()
    preint_engine = ImuPreintegrator(noise_cfg)
    schur_poses = [
        PoseState(
            rotation_wb=exp_so3(np.array([0.05, -0.03, 0.0], dtype=np.float64)),
            position_w_m=np.array([0.0, 0.0, 0.0], dtype=np.float64),
            velocity_w_m_s=np.array([0.3, 0.1, 0.2], dtype=np.float64),
            gyro_bias_rad_s=np.zeros(3, dtype=np.float64),
            acc_bias_m_s2=np.zeros(3, dtype=np.float64),
        ),
        PoseState(
            rotation_wb=exp_so3(np.array([-0.08, 0.12, 0.15], dtype=np.float64)),
            position_w_m=np.array([0.12, -0.05, 0.08], dtype=np.float64),
            velocity_w_m_s=np.array([0.2, 0.15, 0.1], dtype=np.float64),
            gyro_bias_rad_s=np.zeros(3, dtype=np.float64),
            acc_bias_m_s2=np.zeros(3, dtype=np.float64),
        ),
        PoseState(
            rotation_wb=exp_so3(np.array([0.14, -0.09, 0.28], dtype=np.float64)),
            position_w_m=np.array([0.25, 0.04, 0.18], dtype=np.float64),
            velocity_w_m_s=np.array([0.15, 0.05, -0.1], dtype=np.float64),
            gyro_bias_rad_s=np.zeros(3, dtype=np.float64),
            acc_bias_m_s2=np.zeros(3, dtype=np.float64),
        ),
    ]
    schur_segs: list[ImuPreintegrationResult] = []
    for k in range(2):
        seg_samples = [
            MergedImuSample(
                t_s=0.01 * i,
                gyro_rad_s=np.array(
                    [0.2 * (k + 1), -0.15 + 0.02 * i, 0.15],
                    dtype=np.float64,
                ),
                acc_m_s2=np.array(
                    [0.4 * (1 - 2 * k), -0.25, 9.81 + 0.2 * k],
                    dtype=np.float64,
                ),
            )
            for i in range(21)
        ]
        schur_segs.append(
            preint_engine.integrate(
                seg_samples,
                bg_bar=np.zeros(3, dtype=np.float64),
                ba_bar=np.zeros(3, dtype=np.float64),
            )
        )
    schur_imu_links = [
        _ImuLink(frame_i_id=0, frame_j_id=1, preint=schur_segs[0]),
        _ImuLink(frame_i_id=1, frame_j_id=2, preint=schur_segs[1]),
    ]

    schur_wall_pts = np.array(
        [
            [-0.6, -0.5, 2.0],
            [0.6, -0.4, 2.0],
            [-0.5, 0.6, 2.0],
            [0.5, 0.5, 2.0],
            [0.0, 0.1, 2.0],
        ],
        dtype=np.float64,
    )

    def _proj_schur(pt_w: NDArray[np.float64], pose: PoseState) -> NDArray[np.float64]:
        r_wc = pose.rotation_wb @ swf_cfg.r_bc
        p_wc = pose.position_w_m + pose.rotation_wb @ swf_cfg.p_bc_m
        pc = r_wc.T @ (pt_w - p_wc)
        return np.array([float(pc[0] / pc[2]), float(pc[1] / pc[2])], dtype=np.float64)

    schur_vis_links: list[_VisualLink] = []
    for k in range(2):
        for i in range(schur_wall_pts.shape[0]):
            schur_vis_links.append(
                _VisualLink(
                    frame_i_id=k,
                    frame_j_id=k + 1,
                    obs=VisualObservation(
                        track_id=k * 10 + i,
                        u_bar_i=_proj_schur(schur_wall_pts[i], schur_poses[k]),
                        u_bar_j=_proj_schur(schur_wall_pts[i], schur_poses[k + 1]),
                        lambda_min=48000.0,
                        fx_px=471.0,
                        fy_px=471.0,
                    ),
                )
            )

    schur_gyros = [
        np.array([0.10, -0.05, 0.08], dtype=np.float64),
        gyro_1,
        np.array([0.05, -0.02, 0.06], dtype=np.float64),
    ]
    schur_acou_links: list[_AcousticLink] = []
    for k in range(3):
        ev_ak = evaluate_acoustic_factor(
            schur_poses[k], plane0, 0.0, 0.011, 0.0, schur_gyros[k], 25.0, swf_cfg
        )
        cand_ak = AcousticCandidate(
            tau_echo_s=ev_ak.tau_pred_s,
            psr=24.0,
            radial_vel_mps=float(np.dot(plane0.normal_w, schur_poses[k].velocity_w_m_s)),
        )
        pkt_ak = AcousticPacket(
            timestamp_boottime_ns=t0_ns + k * 200_000_000,
            is_unclipped=True,
            temperature_c=25.0,
            candidates=(cand_ak,),
        )
        var_ak = compute_acoustic_variance_s2(
            cand_ak.tau_echo_s, cand_ak.psr, pkt_ak.is_unclipped, pkt_ak.temperature_c, swf_cfg
        )
        schur_acou_links.append(
            _AcousticLink(
                frame_k_id=k,
                packet=pkt_ak,
                dt_ak_s=0.0,
                gyro_meas_rad_s=schur_gyros[k],
                candidate=cand_ak,
                variance_s2=var_ak,
            )
        )

    helper = SwfBackend(swf_cfg)
    sys_eval = helper._assemble_system(
        frame_ids=[0, 1, 2],
        states_map={0: schur_poses[0], 1: schur_poses[1], 2: schur_poses[2]},
        plane=plane0,
        dt_clock_s=0.0,
        imu_links=schur_imu_links,
        vis_links=schur_vis_links,
        acou_links=schur_acou_links,
        prior=None,
        include_prior=False,
        fej_states={},
        fej_plane=None,
        fej_dt_clock_s=None,
    )
    lam_unanchored = sys_eval.hessian.copy()
    weak_bias_prior_diag = 1.0
    for k in range(3):
        lam_unanchored[15 * k + 9 : 15 * k + 15, 15 * k + 9 : 15 * k + 15] += (
            weak_bias_prior_diag * np.eye(6, dtype=np.float64)
        )
    lam_unanchored = 0.5 * (lam_unanchored + lam_unanchored.T)
    schur_svd_eps = 1.0e-6
    lam_p, g_p, h_p, r_p0, evals, num_zeroed = marginalize_schur_fej(
        lam_unanchored,
        sys_eval.gradient,
        m_dim=15,
        svd_eps=schur_svd_eps,
    )
    if num_zeroed != 4:
        raise RuntimeError(f"Expected num_zeroed == 4 for unanchored Schur FEJ, got {num_zeroed}")
    if not (float(evals[3]) < schur_svd_eps and float(evals[4]) > 0.5):
        raise RuntimeError(
            f"Expected wide spectral gap at index 4, got evals[3]={evals[3]:.3e}, "
            f"evals[4]={evals[4]:.3e}"
        )
    nullspace_r = build_gauge_nullspace([schur_poses[1], schur_poses[2]], plane0)
    rel_gauge_leak = float(np.linalg.norm(lam_p @ nullspace_r) / np.linalg.norm(lam_p))
    if rel_gauge_leak >= 1.0e-12:
        raise RuntimeError(f"Schur FEJ gauge leak too large: {rel_gauge_leak:.3e}")

    # 2) Deterministic 3-keyframe SWF solve cycle (init + 2 keyframes).
    swf = SwfBackend(swf_cfg)
    est_init = swf.initialize_static(pose0, plane0, t0_ns, frame_id=0, init_dt_clock_s=0.0)
    kf_inputs: list[KeyframeInput] = []
    for fid, t_ns, _, preint, vis_obs, acou_pkt, gyro_m in steps:
        kf = KeyframeInput(
            frame_id=fid,
            timestamp_boottime_ns=t_ns,
            is_keyframe=True,
            imu_preint=preint,
            visual_observations=vis_obs,
            ref_frame_id=fid - 1,
            gyro_at_kf_rad_s=gyro_m,
            inlier_ratio_model=1.0,
            plane_switch_detected_frontend=False,
            acoustic_packet=acou_pkt,
        )
        kf_inputs.append(kf)
        est_final = swf.process_keyframe(kf)
    if est_final.visual_inliers <= 0 or not est_final.acoustic_accepted:
        raise RuntimeError(
            f"SWF golden solve cycle unexpectedly rejected factors: "
            f"visual_inliers={est_final.visual_inliers}, "
            f"acoustic_accepted={est_final.acoustic_accepted}"
        )

    # 3) Gating case: 3 candidates (clutter, Doppler mismatch, valid winner) + tie-break case.
    gate_cfg = SwfConfig(has_ambient_temp_sensor=True, r_bc=np.eye(3, dtype=np.float64))
    gate_state = PoseState(
        rotation_wb=np.eye(3, dtype=np.float64),
        position_w_m=np.zeros(3, dtype=np.float64),
        velocity_w_m_s=np.array([0.0, 0.0, 0.25], dtype=np.float64),
        gyro_bias_rad_s=np.zeros(3, dtype=np.float64),
        acc_bias_m_s2=np.zeros(3, dtype=np.float64),
    )
    gate_plane = PlaneState(
        normal_w=np.array([0.0, 0.0, 1.0], dtype=np.float64),
        basis_bn=s2_tangent_basis(np.array([0.0, 0.0, 1.0], dtype=np.float64)),
        d_m=2.0,
    )
    p_sub_19 = np.diag(
        np.concatenate(
            (
                np.full(3, 1.0e-4),
                np.full(3, 1.0e-4),
                np.full(3, 1.0e-3),
                np.full(3, 1.0e-5),
                np.full(3, 1.0e-4),
                np.full(2, 1.0e-3),
                np.array([4.0e-4, 1.0e-6]),
            )
        )
    )
    gyro_gate = np.zeros(3, dtype=np.float64)
    ev_gate = evaluate_acoustic_factor(
        gate_state, gate_plane, 0.0, 0.011, 0.0, gyro_gate, 25.0, gate_cfg
    )
    tau_nom = ev_gate.tau_pred_s
    pkt_gate = AcousticPacket(
        timestamp_boottime_ns=t0_ns,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(
            AcousticCandidate(tau_echo_s=tau_nom + 0.004, psr=15.0, radial_vel_mps=0.25),
            AcousticCandidate(tau_echo_s=tau_nom + 1.0e-6, psr=22.0, radial_vel_mps=-0.40),
            AcousticCandidate(tau_echo_s=tau_nom - 2.0e-5, psr=20.0, radial_vel_mps=0.24),
        ),
    )
    gate_res = gate_acoustic_candidates(
        gate_state,
        gate_plane,
        0.0,
        p_sub_19,
        pkt_gate,
        0.0,
        gyro_gate,
        prev_accepted_tau_s=tau_nom + 3.0e-5,
        prev_accepted_dt_s=0.16,
        cfg=gate_cfg,
    )

    pkt_tie = AcousticPacket(
        timestamp_boottime_ns=t0_ns,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(
            AcousticCandidate(tau_echo_s=tau_nom - 1.5e-5, psr=10.0, radial_vel_mps=0.25),
            AcousticCandidate(tau_echo_s=tau_nom - 1.5e-5, psr=28.0, radial_vel_mps=0.25),
        ),
    )
    tie_res = gate_acoustic_candidates(
        gate_state,
        gate_plane,
        0.0,
        p_sub_19,
        pkt_tie,
        0.0,
        gyro_gate,
        prev_accepted_tau_s=tau_nom + 3.0e-5,
        prev_accepted_dt_s=0.16,
        cfg=gate_cfg,
    )

    return {
        "schur_fej_unanchored": {
            "m_dim": 15,
            "svd_eps": schur_svd_eps,
            "weak_bias_prior_diag": weak_bias_prior_diag,
            "lambda_full": _arr(lam_unanchored),
            "g_full": _arr(sys_eval.gradient),
            "expected_lambda_p_trunc": _arr(lam_p),
            "expected_g_p_trunc": _arr(g_p),
            "expected_h_p": _arr(h_p),
            "expected_r_p0": _arr(r_p0),
            "expected_eigenvalues": _arr(evals),
            "expected_num_zeroed": int(num_zeroed),
            "gauge_nullspace_r": _arr(nullspace_r),
            "expected_rel_gauge_leak": rel_gauge_leak,
        },
        "swf_solve_cycle": {
            "init_state": _serialize_pose(pose0),
            "init_plane": _serialize_plane(plane0),
            "init_t_ns": t0_ns,
            "window_size": swf_cfg.window_size,
            "lm_max_iters": swf_cfg.lm_max_iters,
            "r_bc": _arr(swf_cfg.r_bc),
            "p_bc_m": _arr(swf_cfg.p_bc_m),
            "keyframes": [
                {
                    "frame_id": kf.frame_id,
                    "timestamp_boottime_ns": kf.timestamp_boottime_ns,
                    "ref_frame_id": kf.ref_frame_id,
                    "gyro_at_kf_rad_s": _arr(kf.gyro_at_kf_rad_s),
                    "imu_preint": _serialize_preint(kf.imu_preint) if kf.imu_preint else None,
                    "visual_observations": [
                        {
                            "track_id": obs.track_id,
                            "u_bar_i": _arr(obs.u_bar_i),
                            "u_bar_j": _arr(obs.u_bar_j),
                            "lambda_min": float(obs.lambda_min),
                            "fx_px": float(obs.fx_px),
                            "fy_px": float(obs.fy_px),
                        }
                        for obs in kf.visual_observations
                    ],
                    "acoustic_candidates": [
                        {
                            "tau_echo_s": float(c.tau_echo_s),
                            "psr": float(c.psr),
                            "radial_vel_mps": float(c.radial_vel_mps),
                        }
                        for c in (kf.acoustic_packet.candidates if kf.acoustic_packet else ())
                    ],
                }
                for kf in kf_inputs
            ],
            "expected_init": _serialize_swf_estimate(est_init),
            "expected_final": _serialize_swf_estimate(est_final),
        },
        "gating_case": {
            "state_k": _serialize_pose(gate_state),
            "plane": _serialize_plane(gate_plane),
            "p_sub_19_diag": _arr(np.diag(p_sub_19)),
            "prev_accepted_tau_s": float(tau_nom + 3.0e-5),
            "prev_accepted_dt_s": 0.16,
            "candidates": [
                {
                    "tau_echo_s": float(c.tau_echo_s),
                    "psr": float(c.psr),
                    "radial_vel_mps": float(c.radial_vel_mps),
                }
                for c in pkt_gate.candidates
            ],
            "expected": {
                "accepted": bool(gate_res.accepted),
                "candidate_idx": int(gate_res.candidate_idx),
                "mahalanobis_sq": float(gate_res.mahalanobis_sq),
                "nll": float(gate_res.nll),
                "reject_reason": str(gate_res.reject_reason),
            },
            "tie_break": {
                "candidates": [
                    {
                        "tau_echo_s": float(c.tau_echo_s),
                        "psr": float(c.psr),
                        "radial_vel_mps": float(c.radial_vel_mps),
                    }
                    for c in pkt_tie.candidates
                ],
                "expected": {
                    "accepted": bool(tie_res.accepted),
                    "candidate_idx": int(tie_res.candidate_idx),
                    "mahalanobis_sq": float(tie_res.mahalanobis_sq),
                    "nll": float(tie_res.nll),
                },
            },
        },
    }


def _build_swf_partial_reset_section() -> dict[str, Any]:
    swf_cfg, pose0, plane0, t0_ns, steps = _build_3kf_swf_inputs()
    swf = SwfBackend(swf_cfg)
    swf.initialize_static(pose0, plane0, t0_ns, frame_id=0, init_dt_clock_s=0.0)
    for fid, t_ns, _, preint, vis_obs, acou_pkt, gyro_m in steps:
        swf.process_keyframe(
            KeyframeInput(
                frame_id=fid,
                timestamp_boottime_ns=t_ns,
                is_keyframe=True,
                imu_preint=preint,
                visual_observations=vis_obs,
                ref_frame_id=fid - 1,
                gyro_at_kf_rad_s=gyro_m,
                inlier_ratio_model=1.0,
                plane_switch_detected_frontend=False,
                acoustic_packet=acou_pkt,
            )
        )

    pre_reset_est = swf.last_estimate
    assert pre_reset_est is not None

    # Trigger partial reset via plane_switch_detected_frontend with a new wall echo (d ~ 1.35 m).
    c_mps = speed_of_sound_mps(25.0)
    new_tau_s = 2.0 * 1.35 / c_mps
    reset_t_ns = steps[-1][1] + 20_000_000
    reset_pkt = AcousticPacket(
        timestamp_boottime_ns=reset_t_ns,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(AcousticCandidate(tau_echo_s=new_tau_s, psr=26.0, radial_vel_mps=0.0),),
    )
    post_reset_est = swf.process_keyframe(
        KeyframeInput(
            frame_id=3,
            timestamp_boottime_ns=reset_t_ns,
            is_keyframe=True,
            imu_preint=None,
            visual_observations=(),
            ref_frame_id=2,
            gyro_at_kf_rad_s=np.zeros(3, dtype=np.float64),
            inlier_ratio_model=0.1,
            plane_switch_detected_frontend=True,
            acoustic_packet=reset_pkt,
        )
    )

    return {
        "trigger_reason_input": "FRONTEND_FLAG",
        "reset_sonar_tau_echo_s": float(new_tau_s),
        "reset_sonar_psr": 26.0,
        "pre_reset": _serialize_swf_estimate(pre_reset_est),
        "expected_post_reset": _serialize_swf_estimate(post_reset_est),
    }


def build_module_c_golden_payload() -> dict[str, Any]:
    """Assemble full deterministic Module C golden vector payload."""
    return {
        "schema_version": 1,
        "seed": GOLDEN_SEED,
        "git_sha": _git_sha(),
        "rtol": DEFAULT_RTOL,
        "atol": DEFAULT_ATOL,
        "spec_section": DEFAULT_SPEC_SECTION,
        "manifold_and_pt": _build_manifold_and_pt_section(),
        "factors_jacobians": _build_factors_jacobians_section(),
        "swf_lm_and_schur_fej": _build_swf_lm_and_schur_fej_section(),
        "swf_partial_reset": _build_swf_partial_reset_section(),
        "adaptive_eskf": _build_adaptive_eskf_section(),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Export Module C golden vectors JSON.")
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("research/golden_vectors/module_c_swf_backend.json"),
    )
    args = parser.parse_args()
    payload = build_module_c_golden_payload()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(
        json.dumps(payload, separators=(",", ":"), sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(f"Exported Module C golden vectors to {args.out} ({args.out.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
