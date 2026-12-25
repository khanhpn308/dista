"""Acoustic image-source residual, adaptive variance, robust IRLS losses, and Jacobians.

Implements Module C Stage 1 acoustic factor equations from
`docs/module_c_implementation_spec.md` (§3.1, §5.1, §6.1) under the canonical
room-to-wall Hesse plane convention of `docs/adr/ADR-002-plane-normal-and-vio-conventions.md` (§1).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from dista_research.chirp import SPEED_OF_SOUND_TEMP_COEFF, speed_of_sound_mps
from dista_research.so3 import exp_so3, right_jacobian_so3, skew
from dista_research.swf_config import Float64Array, PlaneState, PoseState, SwfConfig

__all__ = [
    "AcousticFactorEvaluation",
    "cauchy_loss_and_weight",
    "compute_acoustic_variance_s2",
    "evaluate_acoustic_factor",
    "huber_loss_and_weight",
]

_MIN_Q_NORM_M: float = 1.0e-12
_PSR_MARGIN_FLOOR: float = 1.0e-6


@dataclass(frozen=True)
class AcousticFactorEvaluation:
    """Evaluated scalar acoustic residual and all 7 analytic Jacobian blocks (Spec §6.1)."""

    residual: float
    j_phi_k: Float64Array
    j_p_k: Float64Array
    j_v_k: Float64Array
    j_bg_k: Float64Array
    j_xi_pi: Float64Array
    j_d: Float64Array
    j_dt: Float64Array
    tau_pred_s: float
    valid: bool


def _invalid_evaluation() -> AcousticFactorEvaluation:
    return AcousticFactorEvaluation(
        residual=0.0,
        j_phi_k=np.zeros((1, 3), dtype=np.float64),
        j_p_k=np.zeros((1, 3), dtype=np.float64),
        j_v_k=np.zeros((1, 3), dtype=np.float64),
        j_bg_k=np.zeros((1, 3), dtype=np.float64),
        j_xi_pi=np.zeros((1, 2), dtype=np.float64),
        j_d=np.zeros((1, 1), dtype=np.float64),
        j_dt=np.zeros((1, 1), dtype=np.float64),
        tau_pred_s=0.0,
        valid=False,
    )


def huber_loss_and_weight(sq_norm: float, delta: float) -> tuple[float, float]:
    """Huber loss rho_H(s) and IRLS weight d(rho_H)/ds = min(1, delta/sqrt(s)) (Spec §5.1)."""
    if not math.isfinite(sq_norm) or not math.isfinite(delta) or delta <= 0.0:
        raise ValueError("sq_norm must be finite and delta must be finite and positive")
    s = max(float(sq_norm), 0.0)
    r = math.sqrt(s)
    if r <= delta:
        return (s, 1.0)
    return (2.0 * delta * r - delta * delta, delta / r)


def cauchy_loss_and_weight(sq_norm: float, delta: float) -> tuple[float, float]:
    """Cauchy robust loss rho_C(s) and IRLS weight d(rho_C)/ds = 1/(1 + s/delta^2) (Spec §5.1)."""
    if not math.isfinite(sq_norm) or not math.isfinite(delta) or delta <= 0.0:
        raise ValueError("sq_norm must be finite and delta must be finite and positive")
    s = max(float(sq_norm), 0.0)
    d2 = delta * delta
    ratio = s / d2
    return (d2 * math.log1p(ratio), 1.0 / (1.0 + ratio))


def compute_acoustic_variance_s2(
    tau_echo_s: float,
    psr: float,
    is_unclipped: bool,
    temp_c: float | None,
    cfg: SwfConfig,
) -> float:
    """Adaptive acoustic measurement variance sigma_acou^2 [s^2] (Spec §3.1 Eq. 75)."""
    if (
        not is_unclipped
        or not math.isfinite(tau_echo_s)
        or tau_echo_s <= 0.0
        or not math.isfinite(psr)
        or psr <= cfg.psr_min
    ):
        return math.inf

    t_eff = cfg.temp_default_c if (temp_c is None or not math.isfinite(temp_c)) else temp_c
    c_mps = speed_of_sound_mps(t_eff)
    if not math.isfinite(c_mps) or c_mps <= 0.0:
        return math.inf

    psr_margin = max(psr - cfg.psr_min, _PSR_MARGIN_FLOOR)
    sigma_psr2 = (cfg.sigma_tau_0_s * cfg.sigma_tau_0_s) * (
        1.0 + cfg.kappa_psr / (psr_margin * psr_margin)
    )
    if not cfg.has_ambient_temp_sensor:
        temp_term = (tau_echo_s * SPEED_OF_SOUND_TEMP_COEFF * cfg.sigma_temp_c) / c_mps
        sigma_t2 = temp_term * temp_term
    else:
        sigma_t2 = 0.0
    return float(sigma_psr2 + sigma_t2)


def _select_lever_arms(
    tau_echo_s: float,
    c_mps: float,
    cfg: SwfConfig,
) -> tuple[Float64Array, Float64Array]:
    """Select collocated midpoint or physical (p_Bs, p_Bm) lever arms (Spec §3.1, D-08)."""
    if cfg.use_collocated_approx and 0.5 * c_mps * tau_echo_s >= cfg.collocated_min_range_m:
        p_ba = cfg.p_ba_m
        return p_ba, p_ba
    return cfg.p_bs_m, cfg.p_bm_m


def _image_source_geometry(
    state: PoseState,
    plane: PlaneState,
    dt_eff_s: float,
    gyro_meas_rad_s: Float64Array,
    p_bs: Float64Array,
    p_bm: Float64Array,
) -> tuple[Float64Array, Float64Array, Float64Array, Float64Array, float, float, float] | None:
    """Compute (R_dt, R_a, s_w, q, q_norm, d_perp_s, d_perp_m) or None if degenerate."""
    omega_hat = gyro_meas_rad_s - state.gyro_bias_rad_s
    r_dt = exp_so3(omega_hat * dt_eff_s)
    r_a = state.rotation_wb @ r_dt
    p_a = state.position_w_m + state.velocity_w_m_s * dt_eff_s
    s_w = p_a + r_a @ p_bs
    m_w = p_a + r_a @ p_bm

    n = plane.normal_w
    d = plane.d_m
    d_perp_s = float(d - np.dot(n, s_w))
    d_perp_m = float(d - np.dot(n, m_w))
    s_img = s_w + 2.0 * d_perp_s * n
    q = s_img - m_w
    q_norm = float(np.linalg.norm(q))

    if (
        not math.isfinite(q_norm)
        or q_norm <= _MIN_Q_NORM_M
        or not math.isfinite(d_perp_s)
        or d_perp_s <= 0.0
        or not math.isfinite(d_perp_m)
        or d_perp_m <= 0.0
        or not np.all(np.isfinite(q))
    ):
        return None
    return r_dt, r_a, s_w, q, q_norm, d_perp_s, d_perp_m


def evaluate_acoustic_factor(
    state_k: PoseState,
    plane: PlaneState,
    dt_clock_s: float,
    tau_echo_s: float,
    dt_ak_s: float,
    gyro_meas_rad_s: Float64Array,
    temp_c: float | None,
    cfg: SwfConfig,
    *,
    fej_state_k: PoseState | None = None,
    fej_plane: PlaneState | None = None,
    fej_dt_clock_s: float | None = None,
) -> AcousticFactorEvaluation:
    """Evaluate image-source acoustic residual and all 7 analytic Jacobian blocks (Spec §6.1).

    The residual is evaluated at the current estimate `(state_k, plane, dt_clock_s)`,
    while all Jacobian blocks are evaluated at the FEJ linearization point
    `(fej_state_k or state_k, fej_plane or plane, fej_dt_clock_s or dt_clock_s)`
    (using explicit `is None` check for `fej_dt_clock_s`).
    """
    gyro_arr = np.asarray(gyro_meas_rad_s, dtype=np.float64)
    if (
        not math.isfinite(tau_echo_s)
        or tau_echo_s <= 0.0
        or not math.isfinite(dt_ak_s)
        or not math.isfinite(dt_clock_s)
        or gyro_arr.shape != (3,)
        or not np.all(np.isfinite(gyro_arr))
    ):
        return _invalid_evaluation()

    dt_j_clock = dt_clock_s if fej_dt_clock_s is None else fej_dt_clock_s
    if not math.isfinite(dt_j_clock):
        return _invalid_evaluation()

    t_eff = cfg.temp_default_c if (temp_c is None or not math.isfinite(temp_c)) else temp_c
    c_mps = speed_of_sound_mps(t_eff)
    if not math.isfinite(c_mps) or c_mps <= 0.0:
        return _invalid_evaluation()

    p_bs, p_bm = _select_lever_arms(tau_echo_s, c_mps, cfg)

    # Residual at current state estimate.
    dt_eff_cur = dt_ak_s + dt_clock_s
    if not math.isfinite(dt_eff_cur):
        return _invalid_evaluation()
    geom_cur = _image_source_geometry(state_k, plane, dt_eff_cur, gyro_arr, p_bs, p_bm)
    if geom_cur is None:
        return _invalid_evaluation()
    _, _, _, _, q_norm_cur, _, _ = geom_cur
    tau_pred_s = q_norm_cur / c_mps
    residual = float(tau_echo_s - tau_pred_s)
    if not math.isfinite(residual):
        return _invalid_evaluation()

    # Analytic Jacobians at FEJ linearization point (Spec §6.1 Eq. 180-188).
    st_j = state_k if fej_state_k is None else fej_state_k
    pl_j = plane if fej_plane is None else fej_plane
    dt_eff_j = dt_ak_s + dt_j_clock
    if not math.isfinite(dt_eff_j):
        return _invalid_evaluation()
    geom_j = _image_source_geometry(st_j, pl_j, dt_eff_j, gyro_arr, p_bs, p_bm)
    if geom_j is None:
        return _invalid_evaluation()
    r_dt_j, r_a_j, s_w_j, q_j, q_norm_j, d_perp_s_j, _ = geom_j

    n_j = pl_j.normal_w
    b_n_j = pl_j.basis_bn
    e_q = q_j / q_norm_j
    eq_dot_n = float(np.dot(e_q, n_j))
    inv_c = 1.0 / c_mps

    eye3 = np.eye(3, dtype=np.float64)
    m_pi_j = eye3 - 2.0 * np.outer(n_j, n_j)
    r_k_j = st_j.rotation_wb
    omega_hat_j = gyro_arr - st_j.gyro_bias_rad_s
    omega_skew_j = skew(omega_hat_j)

    j_p_k = (2.0 * inv_c * eq_dot_n * n_j).reshape(1, 3)
    j_v_k = (2.0 * dt_eff_j * inv_c * eq_dot_n * n_j).reshape(1, 3)
    j_d = np.array([[-2.0 * inv_c * eq_dot_n]], dtype=np.float64)

    j_phi_k = (
        inv_c * (e_q @ (m_pi_j @ r_k_j @ skew(r_dt_j @ p_bs) - r_k_j @ skew(r_dt_j @ p_bm)))
    ).reshape(1, 3)

    s_dot = st_j.velocity_w_m_s + r_a_j @ (omega_skew_j @ p_bs)
    m_dot = st_j.velocity_w_m_s + r_a_j @ (omega_skew_j @ p_bm)
    j_dt = np.array([[-inv_c * float(np.dot(e_q, m_pi_j @ s_dot - m_dot))]], dtype=np.float64)

    j_r_omega = right_jacobian_so3(omega_hat_j * dt_eff_j)
    j_bg_k = (
        -dt_eff_j * inv_c * (e_q @ (m_pi_j @ r_a_j @ skew(p_bs) - r_a_j @ skew(p_bm)) @ j_r_omega)
    ).reshape(1, 3)

    mat_xi = d_perp_s_j * eye3 - np.outer(n_j, s_w_j)
    j_xi_pi = (-2.0 * inv_c * (e_q @ mat_xi @ b_n_j)).reshape(1, 2)

    all_j = (j_phi_k, j_p_k, j_v_k, j_bg_k, j_xi_pi, j_d, j_dt)
    if not all(np.all(np.isfinite(j)) for j in all_j):
        return _invalid_evaluation()

    return AcousticFactorEvaluation(
        residual=residual,
        j_phi_k=j_phi_k,
        j_p_k=j_p_k,
        j_v_k=j_v_k,
        j_bg_k=j_bg_k,
        j_xi_pi=j_xi_pi,
        j_d=j_d,
        j_dt=j_dt,
        tau_pred_s=tau_pred_s,
        valid=True,
    )
