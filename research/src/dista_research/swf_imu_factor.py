"""Module C Stage 1 IMU factor wrapper with FEJ support and MARGIN_SECOND_NEW re-chaining.

Implements:
- `evaluate_imu_factor`: combines the 15D IMU residual at the current states with
  all 10 analytic Jacobian blocks evaluated at the First-Estimates Jacobian (FEJ)
  linearization points (Spec §3.3, §5.2, §6.3).
- `rechain_imu_preintegration`: exact SE(3)/SO(3) composition of two consecutive
  preintegrated IMU segments (a -> b and b -> c) into a -> c for MARGIN_SECOND_NEW
  marginalization (Forster et al. 2017, Spec §5.2).
"""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

from dista_research.imu_preintegration import (
    ImuFactorEvaluation,
    ImuPreintegrationResult,
    evaluate_imu_residual_and_jacobians,
)
from dista_research.so3 import exp_so3, right_jacobian_so3, skew
from dista_research.vio_config import ImuNoiseConfig, PoseState

Float64Array = NDArray[np.float64]


def evaluate_imu_factor(
    state_i: PoseState,
    state_j: PoseState,
    preint: ImuPreintegrationResult,
    gravity_w: Float64Array,
    *,
    fej_state_i: PoseState | None = None,
    fej_state_j: PoseState | None = None,
) -> ImuFactorEvaluation:
    """Evaluate 15D IMU factor with optional First-Estimates Jacobian (FEJ) states.

    When both `fej_state_i` and `fej_state_j` are None, delegates directly to
    `evaluate_imu_residual_and_jacobians`. Otherwise evaluates the residual at
    `(state_i, state_j)` and all 10 Jacobian blocks at
    `(fej_state_i or state_i, fej_state_j or state_j)`.
    """
    if fej_state_i is None and fej_state_j is None:
        return evaluate_imu_residual_and_jacobians(state_i, state_j, preint, gravity_w)

    current_eval = evaluate_imu_residual_and_jacobians(state_i, state_j, preint, gravity_w)
    jac_state_i = fej_state_i if fej_state_i is not None else state_i
    jac_state_j = fej_state_j if fej_state_j is not None else state_j
    fej_eval = evaluate_imu_residual_and_jacobians(jac_state_i, jac_state_j, preint, gravity_w)

    return ImuFactorEvaluation(
        residual=current_eval.residual,
        j_phi_i=fej_eval.j_phi_i,
        j_p_i=fej_eval.j_p_i,
        j_v_i=fej_eval.j_v_i,
        j_bg_i=fej_eval.j_bg_i,
        j_ba_i=fej_eval.j_ba_i,
        j_phi_j=fej_eval.j_phi_j,
        j_p_j=fej_eval.j_p_j,
        j_v_j=fej_eval.j_v_j,
        j_bg_j=fej_eval.j_bg_j,
        j_ba_j=fej_eval.j_ba_j,
    )


def rechain_imu_preintegration(
    preint_ab: ImuPreintegrationResult,
    preint_bc: ImuPreintegrationResult,
    noise_cfg: ImuNoiseConfig,
) -> ImuPreintegrationResult:
    """Compose two consecutive IMU preintegration segments a -> b and b -> c into a -> c.

    Applies first-order bias shift on `preint_bc` from `(bg_bar_bc, ba_bar_bc)` to
    `(bg_bar_ab, ba_bar_ab)`, then composes nominal deltas, 9x9 error-state covariance
    (right-perturbation SO(3)), 15x15 full covariance, and all 5 bias Jacobians.
    """
    dt_ab = float(preint_ab.dt_ij_s)
    dt_bc = float(preint_bc.dt_ij_s)
    dt_ac = dt_ab + dt_bc

    bg_bar_ab = np.asarray(preint_ab.bg_bar_rad_s, dtype=np.float64)
    ba_bar_ab = np.asarray(preint_ab.ba_bar_m_s2, dtype=np.float64)
    dbg = bg_bar_ab - np.asarray(preint_bc.bg_bar_rad_s, dtype=np.float64)
    dba = ba_bar_ab - np.asarray(preint_bc.ba_bar_m_s2, dtype=np.float64)

    phi_bc = preint_bc.j_r_bg @ dbg
    d_r_bc = preint_bc.delta_r @ exp_so3(phi_bc)
    d_v_bc = preint_bc.delta_v_m_s + preint_bc.j_v_bg @ dbg + preint_bc.j_v_ba @ dba
    d_p_bc = preint_bc.delta_p_m + preint_bc.j_p_bg @ dbg + preint_bc.j_p_ba @ dba

    d_r_ab = preint_ab.delta_r
    d_v_ab = preint_ab.delta_v_m_s
    d_p_ab = preint_ab.delta_p_m

    # Nominal composition (Forster et al. 2017).
    d_r_ac = d_r_ab @ d_r_bc
    d_v_ac = d_v_ab + d_r_ab @ d_v_bc
    d_p_ac = d_p_ab + d_v_ab * dt_bc + d_r_ab @ d_p_bc

    # 9x9 error-state propagation [dphi, dv, dp] under right-perturbation dR <- dR * Exp(dphi).
    eye3 = np.eye(3, dtype=np.float64)
    d_r_ab_dv_skew = d_r_ab @ skew(d_v_bc)
    d_r_ab_dp_skew = d_r_ab @ skew(d_p_bc)

    a_ab = np.eye(9, dtype=np.float64)
    a_ab[0:3, 0:3] = d_r_bc.T
    a_ab[3:6, 0:3] = -d_r_ab_dv_skew
    a_ab[6:9, 0:3] = -d_r_ab_dp_skew
    a_ab[6:9, 3:6] = dt_bc * eye3

    b_bc = np.eye(9, dtype=np.float64)
    b_bc[3:6, 3:6] = d_r_ab
    b_bc[6:9, 6:9] = d_r_ab

    cov_9_ac = a_ab @ preint_ab.covariance_9x9 @ a_ab.T + b_bc @ preint_bc.covariance_9x9 @ b_bc.T
    cov_9_ac = 0.5 * (cov_9_ac + cov_9_ac.T)

    cov_15_ac = np.zeros((15, 15), dtype=np.float64)
    cov_15_ac[0:9, 0:9] = cov_9_ac
    cov_15_ac[9:12, 9:12] = (noise_cfg.sigma_bg_rad_s2_sqrt_hz**2) * dt_ac * eye3
    cov_15_ac[12:15, 12:15] = (noise_cfg.sigma_ba_m_s3_sqrt_hz**2) * dt_ac * eye3

    # Exact 5 bias Jacobians w.r.t. (bg_bar_ab, ba_bar_ab).
    j_r_bg_ac = d_r_bc.T @ preint_ab.j_r_bg + right_jacobian_so3(phi_bc) @ preint_bc.j_r_bg
    j_v_bg_ac = preint_ab.j_v_bg - d_r_ab_dv_skew @ preint_ab.j_r_bg + d_r_ab @ preint_bc.j_v_bg
    j_v_ba_ac = preint_ab.j_v_ba + d_r_ab @ preint_bc.j_v_ba
    j_p_bg_ac = (
        preint_ab.j_p_bg
        + preint_ab.j_v_bg * dt_bc
        - d_r_ab_dp_skew @ preint_ab.j_r_bg
        + d_r_ab @ preint_bc.j_p_bg
    )
    j_p_ba_ac = preint_ab.j_p_ba + preint_ab.j_v_ba * dt_bc + d_r_ab @ preint_bc.j_p_ba

    return ImuPreintegrationResult(
        delta_r=d_r_ac,
        delta_v_m_s=d_v_ac,
        delta_p_m=d_p_ac,
        dt_ij_s=dt_ac,
        covariance_15x15=cov_15_ac,
        covariance_9x9=cov_9_ac,
        bg_bar_rad_s=bg_bar_ab.copy(),
        ba_bar_m_s2=ba_bar_ab.copy(),
        j_r_bg=j_r_bg_ac,
        j_v_bg=j_v_bg_ac,
        j_v_ba=j_v_ba_ac,
        j_p_bg=j_p_bg_ac,
        j_p_ba=j_p_ba_ac,
        imu_valid=preint_ab.imu_valid and preint_bc.imu_valid,
        num_steps=preint_ab.num_steps + preint_bc.num_steps,
    )
