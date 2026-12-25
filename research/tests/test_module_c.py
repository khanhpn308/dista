"""Comprehensive Stage 1 Python unit & mathematical verification suite for Module C.

Covers:
1. Central finite-difference Jacobians on the manifold (< 1e-6, tighter where possible):
   - Acoustic factor §6.1 (all 7 blocks, exact & collocated lever arms, non-zero dt & gyro, FEJ).
   - Visual factor §6.2 (all 6 blocks with non-canonical parallel-transported basis B_n, FEJ).
   - IMU factor §6.3 (all 10 blocks with FEJ separation).
   - wall_distance_and_jacobian (§2, all 9 columns).
   - rechain_imu_preintegration (exact composition & 5 bias Jacobians FD).
2. Manifold & parallel-transport invariants (SO(3), S^2, Hesse plane, gauge invariance).
3. Extreme degeneracy regimes & visual cheirality guards (Adaptive ESKF + visual factor).
4. Adaptive ESKF 19D + 25D Stochastic Cloning (symmetry, PSD, sign test H=-J, convergence).
5. Spectral CRLB & ZZB (bounds.py).
6. Module A & B data converters.
7. Config validation (NaN, Inf, out-of-range).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from dista_research.adaptive_eskf import AdaptiveEskf
from dista_research.bounds import (
    compute_fused_fim_crlb,
    crlb_delay_variance_from_beta_s2,
    spectral_rms_bandwidth_hz,
    zzb_delay_variance_from_beta_s2,
)
from dista_research.chirp import generate_up_chirp
from dista_research.config import ChirpConfig
from dista_research.imu_preintegration import ImuPreintegrator, MergedImuSample
from dista_research.so3 import (
    exp_s2,
    exp_so3,
    gauge_invariant_distance_sigma,
    log_s2,
    parallel_transport_basis,
    parallel_transport_rotation,
    plane_boxminus,
    plane_boxplus,
    rot_x,
    rot_y,
    rot_z,
    s2_tangent_basis,
    wall_distance_and_jacobian,
)
from dista_research.sonar_dsp import PairedCandidate, SonarFrameOutput
from dista_research.swf_acoustic_factor import (
    cauchy_loss_and_weight,
    compute_acoustic_variance_s2,
    evaluate_acoustic_factor,
    huber_loss_and_weight,
)
from dista_research.swf_backend import (
    SwfBackend,
    build_gauge_nullspace,
    gate_acoustic_candidates,
    marginalize_schur_fej,
)
from dista_research.swf_config import (
    AcousticCandidate,
    AcousticPacket,
    EskfConfig,
    Float64Array,
    KeyframeInput,
    PlaneState,
    PoseState,
    SwfConfig,
    VisualObservation,
    acoustic_packet_from_sonar_frame,
    keyframe_input_from_vio_frame,
)
from dista_research.swf_imu_factor import evaluate_imu_factor, rechain_imu_preintegration
from dista_research.swf_sim import (
    SimRoomConfig,
    SimScenarioConfig,
    simulate_swf_sequence,
)
from dista_research.swf_visual_factor import (
    compute_visual_covariance_norm,
    evaluate_visual_factor,
)
from dista_research.vio_config import ImuNoiseConfig
from dista_research.vio_frontend import FrontendFrameOutput, VisualFactorMeasurement


def _make_pose(
    rot_wb: Float64Array,
    pos_w_m: Float64Array,
    vel_w_m_s: Float64Array | None = None,
    bg_rad_s: Float64Array | None = None,
    ba_m_s2: Float64Array | None = None,
) -> PoseState:
    return PoseState(
        rotation_wb=rot_wb.astype(np.float64),
        position_w_m=pos_w_m.astype(np.float64),
        velocity_w_m_s=(
            np.zeros(3, dtype=np.float64) if vel_w_m_s is None else vel_w_m_s.astype(np.float64)
        ),
        gyro_bias_rad_s=(
            np.zeros(3, dtype=np.float64) if bg_rad_s is None else bg_rad_s.astype(np.float64)
        ),
        acc_bias_m_s2=(
            np.zeros(3, dtype=np.float64) if ba_m_s2 is None else ba_m_s2.astype(np.float64)
        ),
    )


def _perturb_pose(state: PoseState, idx: int, delta: float) -> PoseState:
    """Apply manifold perturbation along [0:3]=dphi, [3:6]=dp, [6:9]=dv, [9:12]=dbg, [12:15]=dba."""
    vec = np.zeros(15, dtype=np.float64)
    vec[idx] = delta
    return PoseState(
        rotation_wb=state.rotation_wb @ exp_so3(vec[0:3]),
        position_w_m=state.position_w_m + vec[3:6],
        velocity_w_m_s=state.velocity_w_m_s + vec[6:9],
        gyro_bias_rad_s=state.gyro_bias_rad_s + vec[9:12],
        acc_bias_m_s2=state.acc_bias_m_s2 + vec[12:15],
    )


def _perturb_plane(plane: PlaneState, idx: int, delta: float) -> PlaneState:
    """Apply plane manifold perturbation along [0:2]=dxi_pi, [2]=dd."""
    dxi = np.zeros(2, dtype=np.float64)
    dd = 0.0
    if idx < 2:
        dxi[idx] = delta
    else:
        dd = delta
    n_new, b_new, d_new = plane_boxplus(plane.normal_w, plane.basis_bn, plane.d_m, dxi, dd)
    return PlaneState(normal_w=n_new, basis_bn=b_new, d_m=d_new)


def _make_noncanonical_plane(
    normal_w: Float64Array,
    d_m: float,
) -> PlaneState:
    """Create a PlaneState whose basis_bn came from parallel transport (not s2_tangent_basis)."""
    n_unit = normal_w / float(np.linalg.norm(normal_w))
    n_start = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    b_start = s2_tangent_basis(n_start)
    # Rotate around a full octant triangle [0,0,1] -> [1,0,0] -> [0,1,0] -> n_unit (pi/2 holonomy).
    b_1 = parallel_transport_basis(n_start, np.array([1.0, 0.0, 0.0]), b_start)
    b_2 = parallel_transport_basis(np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), b_1)
    b_final = parallel_transport_basis(np.array([0.0, 1.0, 0.0]), n_unit, b_2)
    return PlaneState(normal_w=n_unit, basis_bn=b_final, d_m=d_m)


def _make_synthetic_imu_segment(
    n_steps: int,
    dt_s: float,
    bg_bar: Float64Array,
    ba_bar: Float64Array,
    noise_cfg: ImuNoiseConfig,
    seed: int = 7,
) -> list[MergedImuSample]:
    rng = np.random.default_rng(seed)
    samples: list[MergedImuSample] = []
    for k in range(n_steps + 1):
        t = k * dt_s
        gyro = (
            np.array(
                [0.25 * math.sin(2.1 * t), -0.30 * math.cos(1.7 * t), 0.18 * math.sin(3.0 * t)],
                dtype=np.float64,
            )
            + rng.normal(0.0, 0.01, size=3)
            + bg_bar
        )
        acc = (
            np.array(
                [0.8 * math.cos(1.9 * t), -0.5 * math.sin(2.3 * t), 9.81 + 0.4 * math.sin(1.4 * t)],
                dtype=np.float64,
            )
            + rng.normal(0.0, 0.02, size=3)
            + ba_bar
        )
        samples.append(MergedImuSample(t_s=t, gyro_rad_s=gyro, acc_m_s2=acc))
    _ = noise_cfg
    return samples


# =============================================================================
# 1. Central Finite-Difference Jacobians on the Manifold
# =============================================================================


@pytest.mark.parametrize("use_collocated", [False, True])
def test_acoustic_factor_jacobians_fd(use_collocated: bool) -> None:
    """All 7 acoustic Jacobian blocks match central FD (< 1e-7) for exact & collocated modes."""
    cfg = SwfConfig(
        use_collocated_approx=use_collocated,
        collocated_min_range_m=0.50,
    )
    rot = rot_z(0.27) @ rot_y(-0.18) @ rot_x(0.11)
    state = _make_pose(
        rot,
        np.array([0.15, -0.22, 0.30]),
        vel_w_m_s=np.array([0.35, -0.18, 0.42]),
        bg_rad_s=np.array([0.012, -0.008, 0.015]),
    )
    n_w = np.array([0.14, -0.09, 0.9860020283954796], dtype=np.float64)
    n_w /= float(np.linalg.norm(n_w))
    plane = _make_noncanonical_plane(n_w, d_m=2.1)

    dt_clock_s = 0.012
    dt_ak_s = -0.025
    gyro_meas = np.array([0.45, -0.32, 0.28], dtype=np.float64)
    tau_echo_s = 0.0115

    ev = evaluate_acoustic_factor(
        state, plane, dt_clock_s, tau_echo_s, dt_ak_s, gyro_meas, 23.0, cfg
    )
    assert ev.valid

    eps = 1e-7

    def eval_r(st: PoseState, pl: PlaneState, dtc: float) -> float:
        res = evaluate_acoustic_factor(st, pl, dtc, tau_echo_s, dt_ak_s, gyro_meas, 23.0, cfg)
        assert res.valid
        return res.residual

    # j_phi_k, j_p_k, j_v_k, j_bg_k
    j_pose_analytic = np.hstack((ev.j_phi_k, ev.j_p_k, ev.j_v_k, ev.j_bg_k))
    j_pose_fd = np.zeros((1, 12), dtype=np.float64)
    for col in range(12):
        rp = eval_r(_perturb_pose(state, col, eps), plane, dt_clock_s)
        rm = eval_r(_perturb_pose(state, col, -eps), plane, dt_clock_s)
        j_pose_fd[0, col] = (rp - rm) / (2.0 * eps)
    np.testing.assert_allclose(j_pose_analytic, j_pose_fd, atol=1e-7, rtol=1e-6)

    # j_xi_pi, j_d
    j_plane_analytic = np.hstack((ev.j_xi_pi, ev.j_d))
    j_plane_fd = np.zeros((1, 3), dtype=np.float64)
    for col in range(3):
        rp = eval_r(state, _perturb_plane(plane, col, eps), dt_clock_s)
        rm = eval_r(state, _perturb_plane(plane, col, -eps), dt_clock_s)
        j_plane_fd[0, col] = (rp - rm) / (2.0 * eps)
    np.testing.assert_allclose(j_plane_analytic, j_plane_fd, atol=1e-7, rtol=1e-6)

    # j_dt
    j_dt_fd = (eval_r(state, plane, dt_clock_s + eps) - eval_r(state, plane, dt_clock_s - eps)) / (
        2.0 * eps
    )
    np.testing.assert_allclose(ev.j_dt[0, 0], j_dt_fd, atol=1e-7, rtol=1e-6)


def test_acoustic_factor_fej_separation() -> None:
    """FEJ evaluation computes residual at current state and Jacobians at FEJ state."""
    cfg = SwfConfig(r_bc=np.eye(3), p_bc_m=np.zeros(3))
    st_cur = _make_pose(rot_z(0.1), np.array([0.0, 0.0, 0.3]), np.array([0.2, 0.0, 0.1]))
    st_fej = _make_pose(rot_z(0.25), np.array([0.1, -0.1, 0.5]), np.array([-0.1, 0.2, 0.3]))
    pl_cur = _make_noncanonical_plane(np.array([0.0, 0.0, 1.0]), 2.0)
    pl_fej = _make_noncanonical_plane(np.array([0.1, -0.1, 0.9899494936611665]), 2.2)
    gyro = np.array([0.1, -0.2, 0.05])

    ev_cur = evaluate_acoustic_factor(st_cur, pl_cur, 0.005, 0.010, -0.01, gyro, 25.0, cfg)
    ev_fej_only = evaluate_acoustic_factor(st_fej, pl_fej, 0.0, 0.010, -0.01, gyro, 25.0, cfg)
    ev_mix = evaluate_acoustic_factor(
        st_cur,
        pl_cur,
        0.005,
        0.010,
        -0.01,
        gyro,
        25.0,
        cfg,
        fej_state_k=st_fej,
        fej_plane=pl_fej,
        fej_dt_clock_s=0.0,
    )
    assert ev_mix.valid
    assert ev_mix.residual == pytest.approx(ev_cur.residual, abs=0.0)
    np.testing.assert_array_equal(ev_mix.j_phi_k, ev_fej_only.j_phi_k)
    np.testing.assert_array_equal(ev_mix.j_p_k, ev_fej_only.j_p_k)
    np.testing.assert_array_equal(ev_mix.j_v_k, ev_fej_only.j_v_k)
    np.testing.assert_array_equal(ev_mix.j_bg_k, ev_fej_only.j_bg_k)
    np.testing.assert_array_equal(ev_mix.j_xi_pi, ev_fej_only.j_xi_pi)
    np.testing.assert_array_equal(ev_mix.j_d, ev_fej_only.j_d)
    np.testing.assert_array_equal(ev_mix.j_dt, ev_fej_only.j_dt)


def test_visual_factor_jacobians_fd_noncanonical_basis() -> None:
    """All 6 visual Jacobian blocks match central FD (< 1e-7) with parallel-transported B_n."""
    cfg = SwfConfig(
        r_bc=rot_z(0.15) @ rot_y(-0.12) @ rot_x(0.08),
        p_bc_m=np.array([0.02, -0.03, 0.01], dtype=np.float64),
    )
    state_i = _make_pose(rot_z(0.12) @ rot_x(-0.07), np.array([0.1, -0.05, 0.2]))
    state_j = _make_pose(rot_z(-0.15) @ rot_y(0.14), np.array([0.35, 0.18, 0.42]))
    n_w = np.array([0.18, -0.11, 0.9774968030638259], dtype=np.float64)
    plane = _make_noncanonical_plane(n_w, d_m=2.3)

    # Confirm basis is genuinely rotated relative to s2_tangent_basis(n).
    b_canon = s2_tangent_basis(plane.normal_w)
    assert np.linalg.norm(plane.basis_bn - b_canon) > 1e-2

    u_bar_i = np.array([0.18, -0.14], dtype=np.float64)
    uv_bar_j = np.array([0.05, -0.08], dtype=np.float64)
    ev = evaluate_visual_factor(state_i, state_j, plane, u_bar_i, uv_bar_j, cfg)
    assert ev.valid

    eps = 1e-7

    def eval_r(si: PoseState, sj: PoseState, pl: PlaneState) -> Float64Array:
        res = evaluate_visual_factor(si, sj, pl, u_bar_i, uv_bar_j, cfg)
        assert res.valid
        return res.residual

    # i pose: phi_i, p_i
    ji_analytic = np.hstack((ev.j_phi_i, ev.j_p_i))
    ji_fd = np.zeros((2, 6), dtype=np.float64)
    for col in range(6):
        rp = eval_r(_perturb_pose(state_i, col, eps), state_j, plane)
        rm = eval_r(_perturb_pose(state_i, col, -eps), state_j, plane)
        ji_fd[:, col] = (rp - rm) / (2.0 * eps)
    np.testing.assert_allclose(ji_analytic, ji_fd, atol=1e-7, rtol=1e-6)

    # j pose: phi_j, p_j
    jj_analytic = np.hstack((ev.j_phi_j, ev.j_p_j))
    jj_fd = np.zeros((2, 6), dtype=np.float64)
    for col in range(6):
        rp = eval_r(state_i, _perturb_pose(state_j, col, eps), plane)
        rm = eval_r(state_i, _perturb_pose(state_j, col, -eps), plane)
        jj_fd[:, col] = (rp - rm) / (2.0 * eps)
    np.testing.assert_allclose(jj_analytic, jj_fd, atol=1e-7, rtol=1e-6)

    # plane: xi_pi, d
    jp_analytic = np.hstack((ev.j_xi_pi, ev.j_d))
    jp_fd = np.zeros((2, 3), dtype=np.float64)
    for col in range(3):
        rp = eval_r(state_i, state_j, _perturb_plane(plane, col, eps))
        rm = eval_r(state_i, state_j, _perturb_plane(plane, col, -eps))
        jp_fd[:, col] = (rp - rm) / (2.0 * eps)
    np.testing.assert_allclose(jp_analytic, jp_fd, atol=1e-7, rtol=1e-6)


def test_imu_factor_jacobians_fd_and_fej() -> None:
    """All 10 IMU Jacobian blocks match central FD and FEJ separates residual from Jacobians."""
    noise_cfg = ImuNoiseConfig()
    bg_bar = np.array([0.01, -0.02, 0.005], dtype=np.float64)
    ba_bar = np.array([0.05, -0.03, 0.02], dtype=np.float64)
    samples = _make_synthetic_imu_segment(25, 0.004, bg_bar, ba_bar, noise_cfg, seed=11)
    preint = ImuPreintegrator(noise_cfg).integrate(samples, bg_bar=bg_bar, ba_bar=ba_bar)
    g_w = noise_cfg.gravity_world_m_s2

    st_i = _make_pose(
        rot_z(0.1) @ rot_x(-0.08),
        np.array([0.1, 0.2, 0.3]),
        np.array([0.2, -0.1, 0.05]),
        bg_rad_s=bg_bar + np.array([0.002, -0.001, 0.001]),
        ba_m_s2=ba_bar + np.array([-0.01, 0.02, 0.01]),
    )
    st_j = _make_pose(
        rot_z(0.14) @ rot_y(0.05),
        np.array([0.15, 0.19, 0.32]),
        np.array([0.28, -0.05, 0.08]),
        bg_rad_s=bg_bar + np.array([0.003, 0.000, -0.002]),
        ba_m_s2=ba_bar + np.array([0.005, 0.01, -0.015]),
    )

    ev = evaluate_imu_factor(st_i, st_j, preint, g_w)
    eps = 1e-7
    ji_analytic = np.hstack((ev.j_phi_i, ev.j_p_i, ev.j_v_i, ev.j_bg_i, ev.j_ba_i))
    jj_analytic = np.hstack((ev.j_phi_j, ev.j_p_j, ev.j_v_j, ev.j_bg_j, ev.j_ba_j))
    ji_fd = np.zeros((15, 15), dtype=np.float64)
    jj_fd = np.zeros((15, 15), dtype=np.float64)
    for col in range(15):
        rp_i = evaluate_imu_factor(_perturb_pose(st_i, col, eps), st_j, preint, g_w).residual
        rm_i = evaluate_imu_factor(_perturb_pose(st_i, col, -eps), st_j, preint, g_w).residual
        ji_fd[:, col] = (rp_i - rm_i) / (2.0 * eps)

        rp_j = evaluate_imu_factor(st_i, _perturb_pose(st_j, col, eps), preint, g_w).residual
        rm_j = evaluate_imu_factor(st_i, _perturb_pose(st_j, col, -eps), preint, g_w).residual
        jj_fd[:, col] = (rp_j - rm_j) / (2.0 * eps)

    np.testing.assert_allclose(ji_analytic, ji_fd, atol=1e-6, rtol=1e-6)
    np.testing.assert_allclose(jj_analytic, jj_fd, atol=1e-6, rtol=1e-6)

    # FEJ separation check.
    st_i_fej = _perturb_pose(st_i, 0, 0.05)
    st_j_fej = _perturb_pose(st_j, 4, -0.07)
    ev_fej_ref = evaluate_imu_factor(st_i_fej, st_j_fej, preint, g_w)
    ev_mix = evaluate_imu_factor(
        st_i, st_j, preint, g_w, fej_state_i=st_i_fej, fej_state_j=st_j_fej
    )
    np.testing.assert_array_equal(ev_mix.residual, ev.residual)
    np.testing.assert_array_equal(ev_mix.j_phi_i, ev_fej_ref.j_phi_i)
    np.testing.assert_array_equal(ev_mix.j_p_j, ev_fej_ref.j_p_j)
    np.testing.assert_array_equal(ev_mix.j_v_i, ev_fej_ref.j_v_i)
    np.testing.assert_array_equal(ev_mix.j_bg_j, ev_fej_ref.j_bg_j)
    np.testing.assert_array_equal(ev_mix.j_ba_i, ev_fej_ref.j_ba_i)


def test_wall_distance_and_jacobian_fd() -> None:
    """All 9 columns of wall_distance_and_jacobian match central FD (< 1e-7)."""
    rot = rot_z(0.31) @ rot_y(-0.22) @ rot_x(0.15)
    pos = np.array([0.2, -0.4, 0.6], dtype=np.float64)
    p_bc = np.array([0.03, -0.04, 0.02], dtype=np.float64)
    plane = _make_noncanonical_plane(np.array([0.2, 0.1, 0.9746794344808963]), d_m=2.5)

    _, j_analytic = wall_distance_and_jacobian(
        rot, pos, p_bc, plane.normal_w, plane.basis_bn, plane.d_m
    )
    state = _make_pose(rot, pos)
    eps = 1e-7
    j_fd = np.zeros((1, 9), dtype=np.float64)
    for col in range(6):
        sp = _perturb_pose(state, col, eps)
        sm = _perturb_pose(state, col, -eps)
        dp, _ = wall_distance_and_jacobian(
            sp.rotation_wb, sp.position_w_m, p_bc, plane.normal_w, plane.basis_bn, plane.d_m
        )
        dm, _ = wall_distance_and_jacobian(
            sm.rotation_wb, sm.position_w_m, p_bc, plane.normal_w, plane.basis_bn, plane.d_m
        )
        j_fd[0, col] = (dp - dm) / (2.0 * eps)
    for col in range(3):
        pp = _perturb_plane(plane, col, eps)
        pm = _perturb_plane(plane, col, -eps)
        dp, _ = wall_distance_and_jacobian(rot, pos, p_bc, pp.normal_w, pp.basis_bn, pp.d_m)
        dm, _ = wall_distance_and_jacobian(rot, pos, p_bc, pm.normal_w, pm.basis_bn, pm.d_m)
        j_fd[0, 6 + col] = (dp - dm) / (2.0 * eps)

    np.testing.assert_allclose(j_analytic, j_fd, atol=1e-7, rtol=1e-6)


def test_rechain_imu_preintegration_exact_and_bias_jacobians() -> None:
    """Re-chained preintegration matches full integration (same bias) and FD bias Jacobians."""
    noise_cfg = ImuNoiseConfig()
    bg_bar = np.array([0.01, -0.015, 0.008], dtype=np.float64)
    ba_bar = np.array([0.04, -0.02, 0.01], dtype=np.float64)
    samples = _make_synthetic_imu_segment(40, 0.004, bg_bar, ba_bar, noise_cfg, seed=19)
    split = 18
    t_split = samples[split].t_s
    seg_ab = samples[: split + 1]
    seg_bc = [
        MergedImuSample(t_s=s.t_s - t_split, gyro_rad_s=s.gyro_rad_s, acc_m_s2=s.acc_m_s2)
        for s in samples[split:]
    ]

    integrator = ImuPreintegrator(noise_cfg)
    p_ab = integrator.integrate(seg_ab, bg_bar=bg_bar, ba_bar=ba_bar)
    p_bc = integrator.integrate(seg_bc, bg_bar=bg_bar, ba_bar=ba_bar)
    p_full = integrator.integrate(samples, bg_bar=bg_bar, ba_bar=ba_bar)
    p_chain = rechain_imu_preintegration(p_ab, p_bc, noise_cfg)

    np.testing.assert_allclose(p_chain.delta_r, p_full.delta_r, atol=1e-12)
    np.testing.assert_allclose(p_chain.delta_v_m_s, p_full.delta_v_m_s, atol=1e-12)
    np.testing.assert_allclose(p_chain.delta_p_m, p_full.delta_p_m, atol=1e-12)
    np.testing.assert_allclose(p_chain.covariance_9x9, p_full.covariance_9x9, atol=1e-11)
    np.testing.assert_allclose(p_chain.dt_ij_s, p_full.dt_ij_s, atol=1e-12)

    # Shifted bias on second segment + FD check of all 5 bias Jacobians.
    bg_bc = bg_bar + np.array([0.004, -0.003, 0.002], dtype=np.float64)
    ba_bc = ba_bar + np.array([-0.02, 0.015, 0.01], dtype=np.float64)
    p_bc_shifted = integrator.integrate(seg_bc, bg_bar=bg_bc, ba_bar=ba_bc)
    p_chain_s = rechain_imu_preintegration(p_ab, p_bc_shifted, noise_cfg)

    eps = 1e-6
    j_r_bg_fd = np.zeros((3, 3), dtype=np.float64)
    j_v_bg_fd = np.zeros((3, 3), dtype=np.float64)
    j_p_bg_fd = np.zeros((3, 3), dtype=np.float64)
    j_v_ba_fd = np.zeros((3, 3), dtype=np.float64)
    j_p_ba_fd = np.zeros((3, 3), dtype=np.float64)
    for axis in range(3):
        e = np.zeros(3, dtype=np.float64)
        e[axis] = eps
        pp = rechain_imu_preintegration(
            integrator.integrate(seg_ab, bg_bar=bg_bar + e, ba_bar=ba_bar),
            p_bc_shifted,
            noise_cfg,
        )
        pm = rechain_imu_preintegration(
            integrator.integrate(seg_ab, bg_bar=bg_bar - e, ba_bar=ba_bar),
            p_bc_shifted,
            noise_cfg,
        )
        # Right-perturbation log_so3(R_m^T R_p) / (2 * eps)
        r_diff = pm.delta_r.T @ pp.delta_r
        # Use small-angle vee for exact tangent vector
        j_r_bg_fd[:, axis] = np.array(
            [
                r_diff[2, 1] - r_diff[1, 2],
                r_diff[0, 2] - r_diff[2, 0],
                r_diff[1, 0] - r_diff[0, 1],
            ]
        ) / (4.0 * eps)
        j_v_bg_fd[:, axis] = (pp.delta_v_m_s - pm.delta_v_m_s) / (2.0 * eps)
        j_p_bg_fd[:, axis] = (pp.delta_p_m - pm.delta_p_m) / (2.0 * eps)

        pa = rechain_imu_preintegration(
            integrator.integrate(seg_ab, bg_bar=bg_bar, ba_bar=ba_bar + e),
            p_bc_shifted,
            noise_cfg,
        )
        pb = rechain_imu_preintegration(
            integrator.integrate(seg_ab, bg_bar=bg_bar, ba_bar=ba_bar - e),
            p_bc_shifted,
            noise_cfg,
        )
        j_v_ba_fd[:, axis] = (pa.delta_v_m_s - pb.delta_v_m_s) / (2.0 * eps)
        j_p_ba_fd[:, axis] = (pa.delta_p_m - pb.delta_p_m) / (2.0 * eps)

    np.testing.assert_allclose(p_chain_s.j_r_bg, j_r_bg_fd, atol=1e-5, rtol=1e-4)
    np.testing.assert_allclose(p_chain_s.j_v_bg, j_v_bg_fd, atol=1e-5, rtol=1e-4)
    np.testing.assert_allclose(p_chain_s.j_p_bg, j_p_bg_fd, atol=1e-5, rtol=1e-4)
    np.testing.assert_allclose(p_chain_s.j_v_ba, j_v_ba_fd, atol=1e-5, rtol=1e-4)
    np.testing.assert_allclose(p_chain_s.j_p_ba, j_p_ba_fd, atol=1e-5, rtol=1e-4)


# =============================================================================
# 2. Manifold & Parallel-Transport Invariants
# =============================================================================


def test_manifold_and_parallel_transport_invariants() -> None:
    """SO(3)/S^2/plane roundtrips, antipodal transport, and gauge-invariant sigma."""
    n0 = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    b0 = s2_tangent_basis(n0)
    np.testing.assert_allclose(b0.T @ b0, np.eye(2), atol=1e-12)
    np.testing.assert_allclose(n0 @ b0, np.zeros(2), atol=1e-12)

    # Tiny, general, and antipodal exp_s2 / log_s2 roundtrips.
    for vec in (
        np.array([1e-9, -2e-9, 0.0]),
        np.array([0.45, -0.32, 0.0]),
        np.array([math.pi, 0.0, 0.0]),
    ):
        n1 = exp_s2(n0, vec)
        assert abs(float(np.linalg.norm(n1)) - 1.0) < 1e-12
        recovered = log_s2(n0, n1)
        if np.linalg.norm(vec) < math.pi - 1e-6:
            np.testing.assert_allclose(recovered, vec, atol=1e-10)
        else:
            np.testing.assert_allclose(np.linalg.norm(recovered), math.pi, atol=1e-10)
            np.testing.assert_allclose(exp_s2(n0, recovered), n1, atol=1e-10)

    # Parallel transport rotation including antipodal.
    for n_target in (
        np.array([0.3, -0.6, 0.7416198487095663]),
        np.array([0.0, 0.0, -1.0]),
    ):
        n_target /= float(np.linalg.norm(n_target))
        r_pt = parallel_transport_rotation(n0, n_target)
        np.testing.assert_allclose(r_pt.T @ r_pt, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(float(np.linalg.det(r_pt)), 1.0, atol=1e-12)
        np.testing.assert_allclose(r_pt @ n0, n_target, atol=1e-12)
        b_new = parallel_transport_basis(n0, n_target, b0)
        np.testing.assert_allclose(b_new.T @ b_new, np.eye(2), atol=1e-12)
        np.testing.assert_allclose(n_target @ b_new, np.zeros(2), atol=1e-12)

    # plane_boxplus / plane_boxminus roundtrip.
    dxi = np.array([0.12, -0.08], dtype=np.float64)
    dd = 0.35
    n_p, b_p, d_p = plane_boxplus(n0, b0, 2.0, dxi, dd)
    assert abs(float(np.linalg.norm(n_p)) - 1.0) < 1e-12
    np.testing.assert_allclose(b_p.T @ b_p, np.eye(2), atol=1e-12)
    np.testing.assert_allclose(n_p @ b_p, np.zeros(2), atol=1e-12)
    dxi_rec, dd_rec = plane_boxminus(n0, b0, 2.0, n_p, d_p)
    np.testing.assert_allclose(dxi_rec, dxi, atol=1e-12)
    np.testing.assert_allclose(dd_rec, dd, atol=1e-12)

    # gauge_invariant_distance_sigma invariance under global translation gauge mode.
    n_g = np.array([0.0, 0.0, 1.0])
    b_g = s2_tangent_basis(n_g)
    _, j_d = wall_distance_and_jacobian(
        np.eye(3), np.array([0.0, 0.0, 0.4]), np.zeros(3), n_g, b_g, 2.0
    )
    base_cov = np.diag([1e-4, 1e-4, 1e-4, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 2e-3])
    s_base = gauge_invariant_distance_sigma(j_d, base_cov)
    # Add rank-1 global translation gauge variance along [p_k, d] direction.
    g_vec = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0])
    gauge_cov = base_cov + 100.0 * np.outer(g_vec, g_vec)
    s_gauge = gauge_invariant_distance_sigma(j_d, gauge_cov)
    np.testing.assert_allclose(s_gauge, s_base, atol=1e-10, rtol=1e-10)
    assert math.sqrt(gauge_cov[8, 8]) > 5.0 * s_gauge


# =============================================================================
# 3. Robust Losses, Visual Cheirality, and ESKF Degeneracy
# =============================================================================


def test_huber_cauchy_losses_and_acoustic_variance() -> None:
    """Huber/Cauchy IRLS weights and acoustic variance gating behave as specified."""
    l_in, w_in = huber_loss_and_weight(1.0, 1.345)
    assert l_in == pytest.approx(1.0) and w_in == pytest.approx(1.0)
    l_out, w_out = huber_loss_and_weight(9.0, 1.345)
    assert w_out == pytest.approx(1.345 / 3.0)
    assert l_out == pytest.approx(2.0 * 1.345 * 3.0 - 1.345**2)

    lc, wc = cauchy_loss_and_weight(2.385**2, 2.385)
    assert wc == pytest.approx(0.5)
    assert lc == pytest.approx((2.385**2) * math.log(2.0))

    cfg = SwfConfig(r_bc=np.eye(3), p_bc_m=np.zeros(3))
    assert math.isinf(compute_acoustic_variance_s2(0.01, 20.0, False, 25.0, cfg))
    assert math.isinf(compute_acoustic_variance_s2(0.01, cfg.psr_min, True, 25.0, cfg))
    assert math.isfinite(compute_acoustic_variance_s2(0.01, cfg.psr_min + 5.0, True, 25.0, cfg))


def test_visual_cheirality_guards() -> None:
    """Visual factor returns valid=False on grazing ray, negative z_i, and behind-camera j."""
    cfg = SwfConfig(r_bc=np.eye(3), p_bc_m=np.zeros(3))
    n_w = np.array([0.0, 0.0, 1.0])
    plane = PlaneState(n_w, s2_tangent_basis(n_w), d_m=2.0)

    # Grazing ray: camera rotated 90 deg so ray [0,0,1] is parallel to plane.
    si_graz = _make_pose(rot_y(math.pi / 2.0), np.zeros(3))
    sj_ok = _make_pose(np.eye(3), np.array([0.1, 0.0, 0.0]))
    assert not evaluate_visual_factor(si_graz, sj_ok, plane, np.zeros(2), np.zeros(2), cfg).valid

    # Too close / negative z_i: plane behind camera.
    plane_behind = PlaneState(n_w, s2_tangent_basis(n_w), d_m=-1.0)
    assert not evaluate_visual_factor(
        _make_pose(np.eye(3), np.zeros(3)), sj_ok, plane_behind, np.zeros(2), np.zeros(2), cfg
    ).valid

    # Behind camera j (p_cj_z <= z_min_m).
    sj_past = _make_pose(np.eye(3), np.array([0.0, 0.0, 1.95]))
    assert not evaluate_visual_factor(
        _make_pose(np.eye(3), np.zeros(3)), sj_past, plane, np.zeros(2), np.zeros(2), cfg
    ).valid

    # Low texture lambda_min < lambda_th.
    assert compute_visual_covariance_norm(cfg.lambda_th * 0.5, 471.0, 471.0, cfg) is None


# =============================================================================
# 4. Adaptive ESKF 19D + 25D Stochastic Cloning & Degeneracy
# =============================================================================


def test_eskf_stochastic_cloning_psd_and_cross_cov() -> None:
    """clone_pose -> update_visual -> marginalize_clone keeps exact symmetry & PSD."""
    cfg = EskfConfig()
    eskf = AdaptiveEskf(cfg)
    n_w = np.array([0.0, 0.0, 1.0])
    init_plane = PlaneState(n_w, s2_tangent_basis(n_w), d_m=2.0)
    init_state = _make_pose(np.eye(3), np.zeros(3))
    eskf.initialize(init_state, init_plane, t_ns=0)

    eskf.clone_pose()
    est_cloned = eskf.current_estimate()
    assert est_cloned.clone_active

    # Move camera slightly and add valid planar visual observations.
    dt = 0.05
    eskf.predict_from_imu_sample(
        gyro_rad_s=np.zeros(3),
        acc_m_s2=np.array([0.0, 0.0, 9.81]),
        dt_s=dt,
    )
    sigma_before = eskf.current_estimate().sigma_d_m

    obs: list[VisualObservation] = []
    # 3D points on z=2.0 plane projected into identity R_bc frame.
    swf_cfg = EskfConfig(swf=SwfConfig(r_bc=np.eye(3), p_bc_m=np.zeros(3)))
    eskf2 = AdaptiveEskf(swf_cfg)
    eskf2.initialize(init_state, init_plane, t_ns=0)
    eskf2.clone_pose()
    eskf2.predict_from_imu_sample(np.zeros(3), np.array([1.0, 0.0, 9.81]), dt_s=0.1)
    p_cur = eskf2.current_estimate().state.position_w_m
    for idx, (xw, yw) in enumerate([(-0.4, -0.3), (0.4, -0.3), (-0.4, 0.3), (0.4, 0.3)]):
        pt = np.array([xw, yw, 2.0])
        u_i = np.array([pt[0] / pt[2], pt[1] / pt[2]])
        pj = pt - p_cur
        u_j = np.array([pj[0] / pj[2], pj[1] / pj[2]])
        obs.append(
            VisualObservation(
                track_id=idx,
                u_bar_i=u_i,
                u_bar_j=u_j,
                lambda_min=50_000.0,
                fx_px=471.0,
                fy_px=471.0,
            )
        )
    inliers = eskf2.update_visual(obs)
    assert inliers == 4
    cov_25 = eskf2._p
    assert cov_25.shape == (25, 25)
    np.testing.assert_allclose(cov_25, cov_25.T, atol=1e-13)
    assert float(np.min(np.linalg.eigvalsh(cov_25))) >= -1e-14

    eskf2.marginalize_clone()
    est_after = eskf2.current_estimate()
    assert not est_after.clone_active
    cov_19 = est_after.covariance_19x19
    np.testing.assert_allclose(cov_19, cov_19.T, atol=1e-13)
    assert float(np.min(np.linalg.eigvalsh(cov_19))) >= -1e-14
    assert math.isfinite(sigma_before) and math.isfinite(est_after.sigma_d_m)
    assert est_after.sigma_d_m > 0.0


def test_eskf_acoustic_update_sign_test_h_eq_minus_j() -> None:
    """With H = -J, acoustic update moves d_perp strictly toward the true wall distance."""
    cfg = EskfConfig()
    eskf = AdaptiveEskf(cfg)
    n_w = np.array([0.0, 0.0, 1.0])
    # Deliberately overestimate wall distance: 2.08 m instead of true 2.00 m.
    eskf.initialize(
        _make_pose(np.eye(3), np.zeros(3)), PlaneState(n_w, s2_tangent_basis(n_w), 2.08), 0
    )
    d_before = eskf.current_estimate().d_perp_m
    true_d = 2.00
    c_mps = 331.3 + 0.606 * 25.0
    # Exact bistatic roundtrip delay for p_bs=[0,-0.07,0], p_bm=[0,0.07,0] facing +z.
    tau_true = math.hypot(0.14, 2.0 * true_d) / c_mps
    pkt = AcousticPacket(
        timestamp_boottime_ns=100_000_000,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(AcousticCandidate(tau_echo_s=tau_true, psr=25.0, radial_vel_mps=0.0),),
    )
    accepted = eskf.update_acoustic(pkt, dt_ak_s=0.0, gyro_meas_rad_s=np.zeros(3))
    assert accepted
    d_after = eskf.current_estimate().d_perp_m
    assert abs(d_after - true_d) < abs(d_before - true_d)


def test_eskf_degeneracy_white_wall_and_clipped_sonar() -> None:
    """ESKF keeps sigma_d_m finite & positive under white-wall and clipped-sonar regimes."""
    # (a) White wall: zero visual factors, acoustic still tracks wall distance.
    room = SimRoomConfig()
    sim_ww = simulate_swf_sequence(
        seed=42,
        room=room,
        config=SimScenarioConfig(mode="excited", duration_s=1.5, white_wall=True),
    )
    swf_cfg = SwfConfig(
        p_bs_m=sim_ww.config.p_bs_m,
        p_bm_m=sim_ww.config.p_bm_m,
        r_bc=sim_ww.config.r_bc,
        p_bc_m=sim_ww.config.p_bc_m,
    )
    eskf_ww = AdaptiveEskf(EskfConfig(swf=swf_cfg))
    gt0 = sim_ww.frames[0].gt
    eskf_ww.initialize(
        gt0.pose,
        PlaneState(gt0.plane.normal_w, s2_tangent_basis(gt0.plane.normal_w), gt0.plane.d_m + 0.04),
        t_ns=0,
    )
    for fr in sim_ww.frames[1:]:
        if fr.imu_segment is not None:
            eskf_ww.predict_from_preintegration(fr.imu_segment.preintegration)
        assert eskf_ww.update_visual(()) == 0
        if fr.acoustic_echoes and fr.acoustic_dt_ak_s is not None:
            pkt = AcousticPacket(
                timestamp_boottime_ns=round(fr.t_s * 1e9),
                is_unclipped=True,
                temperature_c=sim_ww.config.temp_assumed_c,
                candidates=tuple(
                    AcousticCandidate(e.tau_s, e.psr, e.v_r_mps) for e in fr.acoustic_echoes
                ),
            )
            eskf_ww.update_acoustic(pkt, fr.acoustic_dt_ak_s, fr.gt.gyro_true_rad_s)
        est = eskf_ww.current_estimate()
        assert math.isfinite(est.sigma_d_m) and est.sigma_d_m > 0.0
    assert abs(eskf_ww.current_estimate().d_perp_m - sim_ww.frames[-1].gt.d_perp_m) < 0.08

    # (b) Clipped sonar: reject all sonar packets cleanly.
    eskf_cl = AdaptiveEskf(EskfConfig(swf=swf_cfg))
    eskf_cl.initialize(
        gt0.pose,
        PlaneState(gt0.plane.normal_w, s2_tangent_basis(gt0.plane.normal_w), gt0.plane.d_m),
        t_ns=0,
    )
    clipped_pkt = AcousticPacket(
        timestamp_boottime_ns=100_000_000,
        is_unclipped=False,
        temperature_c=25.0,
        candidates=(AcousticCandidate(0.011, 25.0, 0.0),),
    )
    low_psr_pkt = AcousticPacket(
        timestamp_boottime_ns=200_000_000,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(AcousticCandidate(0.011, swf_cfg.psr_min - 0.5, 0.0),),
    )
    assert not eskf_cl.update_acoustic(clipped_pkt, 0.0, np.zeros(3))
    assert not eskf_cl.update_acoustic(low_psr_pkt, 0.0, np.zeros(3))
    est_cl = eskf_cl.current_estimate()
    assert math.isfinite(est_cl.sigma_d_m) and est_cl.sigma_d_m > 0.0


def test_eskf_convergence_excited_ism_with_clock_offset() -> None:
    """AdaptiveEskf converges on an excited 3D ISM sequence with non-zero dt_clock_true_s."""
    sim_cfg = SimScenarioConfig(
        mode="excited",
        duration_s=2.5,
        dt_clock_true_s=0.018,
        num_visual_points=25,
    )
    seq = simulate_swf_sequence(seed=101, config=sim_cfg)
    swf_cfg = SwfConfig(
        p_bs_m=sim_cfg.p_bs_m,
        p_bm_m=sim_cfg.p_bm_m,
        r_bc=sim_cfg.r_bc,
        p_bc_m=sim_cfg.p_bc_m,
    )
    eskf = AdaptiveEskf(EskfConfig(swf=swf_cfg))
    gt0 = seq.frames[0].gt
    eskf.initialize(
        gt0.pose,
        PlaneState(gt0.plane.normal_w, s2_tangent_basis(gt0.plane.normal_w), gt0.plane.d_m + 0.05),
        t_ns=0,
        init_dt_clock_s=0.0,
    )
    acou_accepted = 0
    for fr in seq.frames[1:]:
        eskf.clone_pose()
        if fr.imu_segment is not None:
            eskf.predict_from_preintegration(fr.imu_segment.preintegration)
        if fr.visual_matches:
            obs = tuple(
                VisualObservation(
                    track_id=m.point_id,
                    u_bar_i=m.uv_i_norm,
                    u_bar_j=m.uv_j_norm,
                    lambda_min=m.lambda_min,
                    fx_px=sim_cfg.focal_length_px,
                    fy_px=sim_cfg.focal_length_px,
                )
                for m in fr.visual_matches
            )
            eskf.update_visual(obs)
        if fr.acoustic_echoes and fr.acoustic_dt_ak_s is not None:
            pkt = AcousticPacket(
                timestamp_boottime_ns=round(fr.t_s * 1e9),
                is_unclipped=True,
                temperature_c=sim_cfg.temp_assumed_c,
                candidates=tuple(
                    AcousticCandidate(e.tau_s, e.psr, e.v_r_mps) for e in fr.acoustic_echoes
                ),
            )
            if eskf.update_acoustic(pkt, fr.acoustic_dt_ak_s, fr.gt.gyro_true_rad_s):
                acou_accepted += 1
        eskf.marginalize_clone()
        est = eskf.current_estimate()
        assert math.isfinite(est.d_perp_m) and math.isfinite(est.sigma_d_m)

    assert acou_accepted >= 5
    final_est = eskf.current_estimate()
    assert abs(final_est.d_perp_m - seq.frames[-1].gt.d_perp_m) < 0.06


# =============================================================================
# 5. Spectral CRLB & ZZB (bounds.py)
# =============================================================================


def test_spectral_crlb_zzb_and_fused_fim() -> None:
    """Verify spectral beta_rms, high/low SNR ZZB behavior, and degenerate fused FIM CRLB."""
    chirp = generate_up_chirp(ChirpConfig())
    beta_rms = spectral_rms_bandwidth_hz(chirp, 48_000.0)
    assert 560.0 <= beta_rms <= 572.0

    gate_s = 0.020
    snr_hi = 10.0 ** (35.0 / 10.0)
    crlb_hi = crlb_delay_variance_from_beta_s2(snr_hi, beta_rms)
    zzb_hi = zzb_delay_variance_from_beta_s2(snr_hi, beta_rms, gate_s)
    np.testing.assert_allclose(zzb_hi, crlb_hi, rtol=1e-4)

    snr_lo = 10.0 ** (-5.0 / 10.0)
    crlb_lo = crlb_delay_variance_from_beta_s2(snr_lo, beta_rms)
    zzb_lo = zzb_delay_variance_from_beta_s2(snr_lo, beta_rms, gate_s)
    assert zzb_lo > crlb_lo * 10.0

    # Fused FIM CRLB under white wall (I_vis = 0) and clipped sonar (I_acou = 0).
    dim = 4
    i_prior = np.diag([10.0, 10.0, 10.0, 1.0])
    i_imu = np.diag([5.0, 5.0, 5.0, 0.0])
    i_vis = np.diag([0.0, 0.0, 50.0, 20.0])
    i_acou = np.diag([0.0, 0.0, 0.0, 100.0])
    j_d = np.array([0.0, 0.0, -1.0, 1.0])
    res_ww = compute_fused_fim_crlb(np.zeros((dim, dim)), i_acou, i_imu, i_prior, j_d)
    res_cl = compute_fused_fim_crlb(i_vis, np.zeros((dim, dim)), i_imu, i_prior, j_d)
    assert math.isfinite(res_ww.crlb_d_m) and res_ww.crlb_d_m > 0.0
    assert math.isfinite(res_cl.crlb_d_m) and res_cl.crlb_d_m > 0.0


# =============================================================================
# 6. Module A & B Converters (type/shape contract)
# =============================================================================


def test_module_a_and_b_converters() -> None:
    """Verify acoustic_packet_from_sonar_frame and keyframe_input_from_vio_frame."""
    sonar_frame = SonarFrameOutput(
        timestamp_boottime_ns=123_456_789,
        is_unclipped=True,
        max_abs_amplitude=0.45,
        stack_depth_used=1,
        dp_up=None,
        dp_down=None,
        candidates=(
            PairedCandidate(
                tau_echo_s=0.0115,
                distance_m=2.0,
                radial_vel_mps=0.12,
                psr_up=22.0,
                psr_down=20.0,
                psr=21.0,
                amp_up=0.3,
                amp_down=0.28,
                lag_up_samples=552.0,
                lag_down_samples=552.0,
                fwhm_up_samples=3.2,
                fwhm_down_samples=3.3,
                omp_refined=True,
            ),
        ),
    )
    pkt = acoustic_packet_from_sonar_frame(sonar_frame, temperature_c=24.0)
    assert pkt.timestamp_boottime_ns == 123_456_789
    assert pkt.is_unclipped is True
    assert pkt.temperature_c == 24.0
    assert len(pkt.candidates) == 1
    assert pkt.candidates[0].tau_echo_s == pytest.approx(0.0115)

    vio_frame = FrontendFrameOutput(
        frame_id=5,
        t_boottime_ns=200_000_000,
        is_keyframe=True,
        imu_preint=None,
        visual_factors=[
            VisualFactorMeasurement(
                track_id=42,
                u_bar_i=np.array([0.1, -0.2, 1.0]),
                u_bar_j=np.array([0.11, -0.19, 1.0]),
                lambda_min=30_000.0,
                covariance_2x2=np.eye(2) * 1e-5,
            )
        ],
        flow=None,
        median_derotated_parallax_px=3.5,
        inlier_ratio_ransac=0.9,
        inlier_ratio_model=0.88,
        plane_switch_fail_count=0,
        plane_switch_detected=False,
        num_valid_tracks=1,
    )
    kf = keyframe_input_from_vio_frame(
        vio_frame,
        ref_frame_id=4,
        fx_px=471.0,
        fy_px=471.0,
        gyro_at_kf_rad_s=np.array([0.01, -0.02, 0.03]),
        acoustic_packet=pkt,
    )
    assert kf.frame_id == 5
    assert kf.ref_frame_id == 4
    assert len(kf.visual_observations) == 1
    assert kf.visual_observations[0].u_bar_i.shape == (2,)
    assert kf.acoustic_packet is pkt

    # Also verify SwfBackend accepts converter outputs directly.
    backend = SwfBackend(SwfConfig(r_bc=np.eye(3), p_bc_m=np.zeros(3)))
    n_w = np.array([0.0, 0.0, 1.0])
    backend.initialize_static(
        _make_pose(np.eye(3), np.zeros(3)),
        PlaneState(n_w, s2_tangent_basis(n_w), d_m=2.0),
        t_ns=100_000_000,
        frame_id=4,
    )
    est = backend.process_keyframe(kf)
    assert est.initialized and math.isfinite(est.d_perp_m) and math.isfinite(est.sigma_d_m)


# =============================================================================
# 8. Strict FEJ & 4D Gauge Nullspace + MARGIN_SECOND_NEW
# =============================================================================


def test_schur_fej_preserves_exact_4d_gauge_nullspace() -> None:
    """Unanchored graph (IMU + visual + acoustic) keeps exact 4D gauge nullspace after Schur."""
    cfg = SwfConfig(
        r_bc=np.eye(3),
        p_bc_m=np.zeros(3),
        fej_svd_eps=1e-8,
    )
    n_w = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    plane = _make_noncanonical_plane(n_w, d_m=2.2)

    noise_cfg = ImuNoiseConfig()
    g_w = noise_cfg.gravity_world_m_s2
    states = [
        _make_pose(rot_z(0.0) @ rot_x(0.02), np.array([0.0, 0.0, 0.0]), np.array([0.3, 0.1, 0.2])),
        _make_pose(
            rot_z(0.08) @ rot_y(-0.04), np.array([0.12, -0.05, 0.08]), np.array([0.2, 0.15, 0.1])
        ),
        _make_pose(
            rot_z(0.15) @ rot_x(0.03), np.array([0.25, 0.04, 0.18]), np.array([0.15, 0.05, -0.1])
        ),
    ]
    w = len(states)
    dim = 15 * w + 4
    off_g = 15 * w
    lam = np.zeros((dim, dim), dtype=np.float64)
    g_vec = np.zeros(dim, dtype=np.float64)

    # Pure IMU factors between (0,1) and (1,2) — no gauge anchor.
    integrator = ImuPreintegrator(noise_cfg)
    for k in range(w - 1):
        seg = _make_synthetic_imu_segment(
            10, 0.005, np.zeros(3), np.zeros(3), noise_cfg, seed=30 + k
        )
        preint = integrator.integrate(seg, bg_bar=np.zeros(3), ba_bar=np.zeros(3))
        ev_imu = evaluate_imu_factor(states[k], states[k + 1], preint, g_w)
        j_imu = np.zeros((15, dim), dtype=np.float64)
        oi = 15 * k
        oj = 15 * (k + 1)
        j_imu[:, oi : oi + 15] = np.hstack(
            (ev_imu.j_phi_i, ev_imu.j_p_i, ev_imu.j_v_i, ev_imu.j_bg_i, ev_imu.j_ba_i)
        )
        j_imu[:, oj : oj + 15] = np.hstack(
            (ev_imu.j_phi_j, ev_imu.j_p_j, ev_imu.j_v_j, ev_imu.j_bg_j, ev_imu.j_ba_j)
        )
        info_imu = np.linalg.inv(preint.covariance_15x15)
        lam += j_imu.T @ info_imu @ j_imu
        g_vec += j_imu.T @ info_imu @ ev_imu.residual

    # Pure visual factors on wall plane z=2.2.
    wall_pts = [
        np.array([-0.6, -0.5, 2.2]),
        np.array([0.6, -0.4, 2.2]),
        np.array([-0.5, 0.6, 2.2]),
        np.array([0.5, 0.5, 2.2]),
        np.array([0.0, 0.1, 2.2]),
    ]
    info_vis = np.eye(2, dtype=np.float64) * 1e5
    for k in range(w - 1):
        si, sj = states[k], states[k + 1]
        for pt in wall_pts:
            pi = si.rotation_wb.T @ (pt - si.position_w_m)
            pj = sj.rotation_wb.T @ (pt - sj.position_w_m)
            ui = pi[:2] / pi[2]
            uj = pj[:2] / pj[2]
            ev_v = evaluate_visual_factor(si, sj, plane, ui, uj, cfg)
            assert ev_v.valid
            j_v = np.zeros((2, dim), dtype=np.float64)
            oi, oj = 15 * k, 15 * (k + 1)
            j_v[:, oi : oi + 3] = ev_v.j_phi_i
            j_v[:, oi + 3 : oi + 6] = ev_v.j_p_i
            j_v[:, oj : oj + 3] = ev_v.j_phi_j
            j_v[:, oj + 3 : oj + 6] = ev_v.j_p_j
            j_v[:, off_g : off_g + 2] = ev_v.j_xi_pi
            j_v[:, off_g + 2 : off_g + 3] = ev_v.j_d
            lam += j_v.T @ info_vis @ j_v
            g_vec += j_v.T @ info_vis @ ev_v.residual

    # Acoustic factors on each keyframe.
    info_acou = 1e8
    for k, st in enumerate(states):
        gyro = np.array([0.1, -0.05, 0.08], dtype=np.float64)
        ev_a = evaluate_acoustic_factor(st, plane, 0.0, 0.012, 0.0, gyro, 25.0, cfg)
        assert ev_a.valid
        j_a = np.zeros((1, dim), dtype=np.float64)
        ok = 15 * k
        j_a[:, ok : ok + 3] = ev_a.j_phi_k
        j_a[:, ok + 3 : ok + 6] = ev_a.j_p_k
        j_a[:, ok + 6 : ok + 9] = ev_a.j_v_k
        j_a[:, ok + 9 : ok + 12] = ev_a.j_bg_k
        j_a[:, off_g : off_g + 2] = ev_a.j_xi_pi
        j_a[:, off_g + 2 : off_g + 3] = ev_a.j_d
        j_a[:, off_g + 3 : off_g + 4] = ev_a.j_dt
        lam += info_acou * (j_a.T @ j_a)
        g_vec += info_acou * (j_a.T.ravel() * ev_a.residual)

    # Weak non-gauge bias prior (1.0 * I_6 on bg/ba, orthogonal to the 4D SE(3) gauge; D-12).
    for k in range(w):
        lam[15 * k + 9 : 15 * k + 15, 15 * k + 9 : 15 * k + 15] += np.eye(6, dtype=np.float64)

    # Marginalize x_0 (m_dim = 15) with strict FEJ truncation.
    schur_svd_eps = 1.0e-6
    lam_p, _, _, _, evals, num_zeroed = marginalize_schur_fej(
        lam, g_vec, m_dim=15, svd_eps=schur_svd_eps
    )
    assert num_zeroed == 4
    assert float(evals[3]) < schur_svd_eps
    assert float(evals[4]) > 0.5

    n_r = build_gauge_nullspace(states[1:], plane)
    rel_leak = float(np.linalg.norm(lam_p @ n_r)) / float(np.linalg.norm(lam_p))
    assert rel_leak < 1e-12


def test_margin_second_new_rechains_imu() -> None:
    """When window fills with non-keyframe at W-2, MARGIN_SECOND_NEW drops W-2 and re-chains."""
    cfg = SwfConfig(window_size=4, r_bc=np.eye(3), p_bc_m=np.zeros(3))
    backend = SwfBackend(cfg)
    noise_cfg = cfg.imu
    integrator = ImuPreintegrator(noise_cfg)
    n_w = np.array([0.0, 0.0, 1.0])
    backend.initialize_static(
        _make_pose(np.eye(3), np.zeros(3)),
        PlaneState(n_w, s2_tangent_basis(n_w), d_m=2.0),
        t_ns=0,
        frame_id=0,
    )
    for fid in range(1, 5):
        seg = _make_synthetic_imu_segment(
            10, 0.005, np.zeros(3), np.zeros(3), noise_cfg, seed=50 + fid
        )
        preint = integrator.integrate(seg, bg_bar=np.zeros(3), ba_bar=np.zeros(3))
        kf = KeyframeInput(
            frame_id=fid,
            timestamp_boottime_ns=fid * 50_000_000,
            is_keyframe=(fid != 3),  # frame 3 is non-keyframe -> W-2 when frame 4 arrives
            imu_preint=preint,
            visual_observations=(),
            ref_frame_id=fid - 1,
            gyro_at_kf_rad_s=np.zeros(3),
        )
        est = backend.process_keyframe(kf)
        if fid == 4:
            assert est.margin_strategy == "MARGIN_SECOND_NEW"
            assert 3 not in backend.frame_ids
            assert backend.window_len == 4
            assert math.isfinite(est.d_perp_m) and math.isfinite(est.sigma_d_m)


# =============================================================================
# 9. Motion-Guided Ellipsoidal Gating
# =============================================================================


def test_motion_guided_ellipsoidal_gating() -> None:
    """Verify chi2 gate, sign check, deadzone bypass, Doppler gate, and NLL tie-break."""
    cfg = SwfConfig(
        v_sign_deadzone_mps=0.05,
        v_doppler_gate_mps=0.25,
        gating_chi2_threshold=9.21,
    )
    n_w = np.array([0.0, 0.0, 1.0])
    plane = PlaneState(n_w, s2_tangent_basis(n_w), d_m=2.0)
    c_mps = 331.3 + 0.606 * 25.0
    tau_exact = math.hypot(0.14, 4.0) / c_mps
    p_sub = np.eye(19, dtype=np.float64) * 1e-6

    # 1. Clutter echo outside chi2 gate rejected.
    st_static = _make_pose(np.eye(3), np.zeros(3), vel_w_m_s=np.zeros(3))
    pkt_clutter = AcousticPacket(
        timestamp_boottime_ns=100_000_000,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(AcousticCandidate(tau_echo_s=tau_exact + 0.005, psr=25.0, radial_vel_mps=0.0),),
    )
    res_cl = gate_acoustic_candidates(
        st_static, plane, 0.0, p_sub, pkt_clutter, 0.0, np.zeros(3), None, None, cfg
    )
    assert not res_cl.accepted and res_cl.reject_reason == "MAHA_GATE"

    # 2. Wrong Delta-tau sign rejected when |v_r| > 0.05 m/s.
    st_moving = _make_pose(np.eye(3), np.zeros(3), vel_w_m_s=np.array([0.0, 0.0, 0.20]))
    pkt_wrong_sign = AcousticPacket(
        timestamp_boottime_ns=200_000_000,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(AcousticCandidate(tau_echo_s=tau_exact, psr=25.0, radial_vel_mps=0.20),),
    )
    res_ws = gate_acoustic_candidates(
        st_moving,
        plane,
        0.0,
        p_sub,
        pkt_wrong_sign,
        0.0,
        np.zeros(3),
        prev_accepted_tau_s=tau_exact - 1e-5,  # tau increased while approaching wall (v_r > 0)
        prev_accepted_dt_s=0.1,
        cfg=cfg,
    )
    assert not res_ws.accepted and res_ws.reject_reason == "SIGN_MISMATCH"

    # 3. Deadzone |v_r| <= 0.05 m/s bypasses sign check.
    st_slow = _make_pose(np.eye(3), np.zeros(3), vel_w_m_s=np.array([0.0, 0.0, 0.02]))
    pkt_slow = AcousticPacket(
        timestamp_boottime_ns=200_000_000,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(AcousticCandidate(tau_echo_s=tau_exact, psr=25.0, radial_vel_mps=0.02),),
    )
    res_dz = gate_acoustic_candidates(
        st_slow,
        plane,
        0.0,
        p_sub,
        pkt_slow,
        0.0,
        np.zeros(3),
        prev_accepted_tau_s=tau_exact - 1e-5,
        prev_accepted_dt_s=0.1,
        cfg=cfg,
    )
    assert res_dz.accepted

    # 4. Doppler mismatch rejected.
    pkt_dop = AcousticPacket(
        timestamp_boottime_ns=200_000_000,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(AcousticCandidate(tau_echo_s=tau_exact, psr=25.0, radial_vel_mps=0.80),),
    )
    res_dop = gate_acoustic_candidates(
        st_moving, plane, 0.0, p_sub, pkt_dop, 0.0, np.zeros(3), None, None, cfg
    )
    assert not res_dop.accepted and res_dop.reject_reason == "DOPPLER_GATE"

    # 5. Multiple valid candidates tie-broken by minimizing NLL.
    pkt_multi = AcousticPacket(
        timestamp_boottime_ns=200_000_000,
        is_unclipped=True,
        temperature_c=25.0,
        candidates=(
            AcousticCandidate(tau_echo_s=tau_exact + 1.5e-5, psr=20.0, radial_vel_mps=0.0),
            AcousticCandidate(tau_echo_s=tau_exact, psr=25.0, radial_vel_mps=0.0),
        ),
    )
    res_multi = gate_acoustic_candidates(
        st_static, plane, 0.0, p_sub, pkt_multi, 0.0, np.zeros(3), None, None, cfg
    )
    assert res_multi.accepted and res_multi.candidate_idx == 1


# =============================================================================
# 10. SWF Degeneracy, Plane-Switch 3-Criterion Triggers & Partial Reset
# =============================================================================


def test_swf_degeneracy_white_wall_and_clipped_sonar() -> None:
    """SWF keeps sigma_d_m finite & positive under white-wall and clipped-sonar regimes."""
    sim_cfg = SimScenarioConfig(mode="excited", duration_s=1.5, white_wall=True)
    seq_ww = simulate_swf_sequence(seed=7, config=sim_cfg)
    cfg = SwfConfig(
        window_size=6,
        p_bs_m=sim_cfg.p_bs_m,
        p_bm_m=sim_cfg.p_bm_m,
        r_bc=sim_cfg.r_bc,
        p_bc_m=sim_cfg.p_bc_m,
    )
    be_ww = SwfBackend(cfg)
    gt0 = seq_ww.frames[0].gt
    be_ww.initialize_static(
        gt0.pose,
        PlaneState(gt0.plane.normal_w, s2_tangent_basis(gt0.plane.normal_w), gt0.plane.d_m + 0.03),
        t_ns=0,
        frame_id=0,
    )
    for fr in seq_ww.frames[1:]:
        pkt = None
        if fr.acoustic_echoes:
            pkt = AcousticPacket(
                timestamp_boottime_ns=round((fr.t_s + (fr.acoustic_dt_ak_s or 0.0)) * 1e9),
                is_unclipped=True,
                temperature_c=sim_cfg.temp_assumed_c,
                candidates=tuple(
                    AcousticCandidate(e.tau_s, e.psr, e.v_r_mps) for e in fr.acoustic_echoes
                ),
            )
        est = be_ww.process_keyframe(
            KeyframeInput(
                frame_id=fr.frame_idx,
                timestamp_boottime_ns=round(fr.t_s * 1e9),
                is_keyframe=True,
                imu_preint=fr.imu_segment.preintegration if fr.imu_segment else None,
                visual_observations=(),
                ref_frame_id=fr.frame_idx - 1,
                gyro_at_kf_rad_s=fr.gt.gyro_true_rad_s,
                acoustic_packet=pkt,
            )
        )
        assert math.isfinite(est.sigma_d_m) and est.sigma_d_m > 0.0
    assert (
        abs(
            be_ww.process_keyframe(
                KeyframeInput(
                    frame_id=seq_ww.frames[-1].frame_idx + 1,
                    timestamp_boottime_ns=round(seq_ww.frames[-1].t_s * 1e9) + 100_000_000,
                    is_keyframe=True,
                    imu_preint=None,
                    visual_observations=(),
                    ref_frame_id=seq_ww.frames[-1].frame_idx,
                    gyro_at_kf_rad_s=np.zeros(3),
                    acoustic_packet=None,
                )
            ).d_perp_m
            - seq_ww.frames[-1].gt.d_perp_m
        )
        < 0.15
    )

    # Clipped / low-PSR sonar: rejected cleanly.
    seq_cl = simulate_swf_sequence(
        seed=8, config=SimScenarioConfig(mode="excited", duration_s=1.0, num_visual_points=20)
    )
    be_cl = SwfBackend(cfg)
    gt0_c = seq_cl.frames[0].gt
    be_cl.initialize_static(
        gt0_c.pose,
        PlaneState(gt0_c.plane.normal_w, s2_tangent_basis(gt0_c.plane.normal_w), gt0_c.plane.d_m),
        t_ns=0,
        frame_id=0,
    )
    for fr in seq_cl.frames[1:6]:
        bad_pkt = AcousticPacket(
            timestamp_boottime_ns=round(fr.t_s * 1e9),
            is_unclipped=(fr.frame_idx % 2 == 0),
            temperature_c=25.0,
            candidates=(AcousticCandidate(0.011, cfg.psr_min - 1.0, 0.0),),
        )
        obs = tuple(
            VisualObservation(
                track_id=m.point_id,
                u_bar_i=m.uv_i_norm,
                u_bar_j=m.uv_j_norm,
                lambda_min=m.lambda_min,
                fx_px=471.0,
                fy_px=471.0,
            )
            for m in fr.visual_matches
        )
        est = be_cl.process_keyframe(
            KeyframeInput(
                frame_id=fr.frame_idx,
                timestamp_boottime_ns=round(fr.t_s * 1e9),
                is_keyframe=True,
                imu_preint=fr.imu_segment.preintegration if fr.imu_segment else None,
                visual_observations=obs,
                ref_frame_id=fr.frame_idx - 1,
                gyro_at_kf_rad_s=fr.gt.gyro_true_rad_s,
                acoustic_packet=bad_pkt,
            )
        )
        assert not est.acoustic_accepted
        assert math.isfinite(est.sigma_d_m) and est.sigma_d_m > 0.0


def test_swf_plane_switch_criteria_and_partial_reset() -> None:
    """All 3 plane-switch criteria trigger reset; partial_reset preserves kinematics and dt."""
    cfg = SwfConfig(
        window_size=5,
        reset_n_fail=3,
        reset_inlier_ratio=0.40,
        reset_chi2_dof=5.0,
        reset_sonar_jump_tol_m=0.05,
        r_bc=np.eye(3),
        p_bc_m=np.zeros(3),
    )
    n_w = np.array([0.0, 0.0, 1.0])
    init_pose = _make_pose(
        rot_z(0.1),
        np.array([0.2, -0.1, 0.3]),
        vel_w_m_s=np.array([0.05, 0.0, 0.0]),
        bg_rad_s=np.array([0.005, -0.004, 0.002]),
        ba_m_s2=np.array([0.02, -0.01, 0.01]),
    )

    # Criterion 1: Visual inlier drop (3 consecutive textured keyframes).
    be1 = SwfBackend(cfg)
    be1.initialize_static(
        init_pose, PlaneState(n_w, s2_tangent_basis(n_w), 2.0), t_ns=0, frame_id=0
    )
    textured_obs = (
        VisualObservation(
            track_id=1,
            u_bar_i=np.array([0.05, -0.05]),
            u_bar_j=np.array([0.05, -0.05]),
            lambda_min=50_000.0,
            fx_px=471.0,
            fy_px=471.0,
        ),
    )
    triggered_vis = False
    for fid in range(1, 5):
        est = be1.process_keyframe(
            KeyframeInput(
                frame_id=fid,
                timestamp_boottime_ns=fid * 100_000_000,
                is_keyframe=True,
                imu_preint=None,
                visual_observations=textured_obs,
                ref_frame_id=fid - 1,
                gyro_at_kf_rad_s=np.zeros(3),
                inlier_ratio_model=0.15,
            )
        )
        if est.reset_triggered:
            assert est.reset_reason == "VISUAL_INLIER_DROP"
            triggered_vis = True
            break
    assert triggered_vis

    # Criterion 2: Consistent same-sign sonar step jump (3 consecutive clean pulses).
    be2 = SwfBackend(cfg)
    be2.initialize_static(
        init_pose, PlaneState(n_w, s2_tangent_basis(n_w), 2.0), t_ns=0, frame_id=0
    )
    c_mps = 331.3 + 0.606 * 25.0
    tau_jump = math.hypot(0.14, 2.0 * 3.0) / c_mps  # jumped from 1.7m -> 3.0m
    triggered_sonar = False
    for fid in range(1, 5):
        pkt = AcousticPacket(
            timestamp_boottime_ns=fid * 100_000_000,
            is_unclipped=True,
            temperature_c=25.0,
            candidates=(AcousticCandidate(tau_jump, 25.0, 0.0),),
        )
        est = be2.process_keyframe(
            KeyframeInput(
                frame_id=fid,
                timestamp_boottime_ns=fid * 100_000_000,
                is_keyframe=True,
                imu_preint=None,
                visual_observations=(),
                ref_frame_id=fid - 1,
                gyro_at_kf_rad_s=np.zeros(3),
                acoustic_packet=pkt,
            )
        )
        if est.reset_triggered:
            assert est.reset_reason == "SONAR_STEP_JUMP"
            triggered_sonar = True
            break
    assert triggered_sonar

    # Criterion 3: chi2_dof blowup via mutually inconsistent visual obs with IMU constraint.
    be3 = SwfBackend(cfg)
    be3.initialize_static(
        init_pose, PlaneState(n_w, s2_tangent_basis(n_w), 2.0), t_ns=0, frame_id=0
    )
    integrator3 = ImuPreintegrator(cfg.imu)
    static_imu = integrator3.integrate(
        [
            MergedImuSample(
                t_s=0.005 * k,
                gyro_rad_s=init_pose.gyro_bias_rad_s.copy(),
                acc_m_s2=init_pose.rotation_wb.T @ (-cfg.imu.gravity_world_m_s2)
                + init_pose.acc_bias_m_s2,
            )
            for k in range(21)
        ],
        bg_bar=init_pose.gyro_bias_rad_s,
        ba_bar=init_pose.acc_bias_m_s2,
    )
    bad_vis = tuple(
        VisualObservation(
            track_id=i,
            u_bar_i=np.array([0.04 * i - 0.10, -0.05 + 0.03 * (i % 2)]),
            u_bar_j=np.array(
                [
                    0.04 * i - 0.10 + (0.012 if i % 2 == 0 else -0.012),
                    -0.05 + 0.03 * (i % 2) + (-0.012 if i % 2 == 0 else 0.012),
                ]
            ),
            lambda_min=50_000.0,
            fx_px=471.0,
            fy_px=471.0,
        )
        for i in range(6)
    )
    triggered_chi2 = False
    for fid in range(1, 6):
        est = be3.process_keyframe(
            KeyframeInput(
                frame_id=fid,
                timestamp_boottime_ns=fid * 100_000_000,
                is_keyframe=True,
                imu_preint=static_imu,
                visual_observations=bad_vis,
                ref_frame_id=fid - 1,
                gyro_at_kf_rad_s=init_pose.gyro_bias_rad_s.copy(),
            )
        )
        if est.reset_triggered:
            assert est.reset_reason == "CHI2_DOF_BLOWUP"
            triggered_chi2 = True
            break
    assert triggered_chi2

    # Partial reset preserves kinematics & dt_clock_s and builds non-singular prior.
    be_r = SwfBackend(cfg)
    be_r.initialize_static(
        init_pose,
        PlaneState(n_w, s2_tangent_basis(n_w), 2.0),
        t_ns=0,
        frame_id=0,
        init_dt_clock_s=0.017,
    )
    st_before = be_r.states[-1]
    dt_before = be_r.dt_clock_s
    n_new = np.array([1.0, 0.0, 0.0])
    new_plane = PlaneState(n_new, s2_tangent_basis(n_new), d_m=2.5)
    be_r.partial_reset("SONAR_STEP_JUMP", new_plane_override=new_plane)
    st_after = be_r.states[-1]
    np.testing.assert_allclose(st_after.rotation_wb, st_before.rotation_wb, atol=1e-12)
    np.testing.assert_allclose(st_after.position_w_m, st_before.position_w_m, atol=1e-12)
    np.testing.assert_allclose(st_after.velocity_w_m_s, st_before.velocity_w_m_s, atol=1e-12)
    np.testing.assert_allclose(st_after.gyro_bias_rad_s, st_before.gyro_bias_rad_s, atol=1e-12)
    np.testing.assert_allclose(st_after.acc_bias_m_s2, st_before.acc_bias_m_s2, atol=1e-12)
    assert be_r.dt_clock_s == pytest.approx(dt_before, abs=1e-12)
    assert be_r.window_len == 1
    np.testing.assert_allclose(be_r.plane.normal_w, n_new, atol=1e-12)
    assert be_r.last_estimate is not None
    assert math.isfinite(be_r.last_estimate.sigma_d_m) and be_r.last_estimate.sigma_d_m > 0.0


def test_swf_convergence_excited_ism_with_clock_offset() -> None:
    """SwfBackend converges accurately on an excited 3D ISM sequence with dt_clock_true_s != 0."""
    sim_cfg = SimScenarioConfig(
        mode="excited",
        duration_s=2.5,
        dt_clock_true_s=0.015,
        num_visual_points=25,
    )
    seq = simulate_swf_sequence(seed=202, config=sim_cfg)
    cfg = SwfConfig(
        window_size=6,
        p_bs_m=sim_cfg.p_bs_m,
        p_bm_m=sim_cfg.p_bm_m,
        r_bc=sim_cfg.r_bc,
        p_bc_m=sim_cfg.p_bc_m,
    )
    backend = SwfBackend(cfg)
    gt0 = seq.frames[0].gt
    backend.initialize_static(
        gt0.pose,
        PlaneState(gt0.plane.normal_w, s2_tangent_basis(gt0.plane.normal_w), gt0.plane.d_m + 0.04),
        t_ns=0,
        frame_id=0,
        init_dt_clock_s=0.0,
    )
    acou_accepted = 0
    last_est = None
    for fr in seq.frames[1:]:
        pkt = None
        if fr.acoustic_echoes:
            pkt = AcousticPacket(
                timestamp_boottime_ns=round((fr.t_s + (fr.acoustic_dt_ak_s or 0.0)) * 1e9),
                is_unclipped=True,
                temperature_c=sim_cfg.temp_assumed_c,
                candidates=tuple(
                    AcousticCandidate(e.tau_s, e.psr, e.v_r_mps) for e in fr.acoustic_echoes
                ),
            )
        obs = tuple(
            VisualObservation(
                track_id=m.point_id,
                u_bar_i=m.uv_i_norm,
                u_bar_j=m.uv_j_norm,
                lambda_min=m.lambda_min,
                fx_px=sim_cfg.focal_length_px,
                fy_px=sim_cfg.focal_length_px,
            )
            for m in fr.visual_matches
        )
        last_est = backend.process_keyframe(
            KeyframeInput(
                frame_id=fr.frame_idx,
                timestamp_boottime_ns=round(fr.t_s * 1e9),
                is_keyframe=True,
                imu_preint=fr.imu_segment.preintegration if fr.imu_segment else None,
                visual_observations=obs,
                ref_frame_id=fr.frame_idx - 1,
                gyro_at_kf_rad_s=fr.gt.gyro_true_rad_s,
                acoustic_packet=pkt,
            )
        )
        if last_est.acoustic_accepted:
            acou_accepted += 1
        assert math.isfinite(last_est.d_perp_m) and math.isfinite(last_est.sigma_d_m)

    assert last_est is not None
    assert acou_accepted >= 3
    assert abs(last_est.d_perp_m - seq.frames[-1].gt.d_perp_m) < 0.08


# =============================================================================
# 7. Config Validation
# =============================================================================


@pytest.mark.parametrize(
    "kwargs",
    [
        {"window_size": 0},
        {"window_size": 16},
        {"sigma_tau_0_s": math.nan},
        {"sigma_tau_0_s": math.inf},
        {"sigma_tau_0_s": 0.0},
        {"psr_min": -1.0},
        {"reset_inlier_ratio": 0.0},
        {"reset_inlier_ratio": 1.5},
        {"temp_default_c": math.nan},
        {"p_bs_m": np.array([math.nan, 0.0, 0.0])},
    ],
)
def test_swf_config_rejects_invalid_values(kwargs: dict[str, object]) -> None:
    """SwfConfig rejects NaN, Inf, and out-of-range values."""
    with pytest.raises(ValueError):
        SwfConfig(**kwargs)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"dt_random_walk_s_sqrt_hz": 0.0},
        {"init_pos_sigma_m": math.nan},
        {"init_d_sigma_m": math.inf},
        {"init_rot_sigma_rad": -0.01},
    ],
)
def test_eskf_config_rejects_invalid_values(kwargs: dict[str, object]) -> None:
    """EskfConfig rejects NaN, Inf, and non-positive sigmas."""
    with pytest.raises(ValueError):
        EskfConfig(**kwargs)
