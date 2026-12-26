"""Module C Stage 1 core Sliding-Window Factor Graph (SWF) backend.

Implements:
- `PriorFactor` and standalone `marginalize_schur_fej` (strict FEJ Schur complement
  with eigenvalue nullspace truncation, Spec §5.2).
- `build_gauge_nullspace` (4D SE(3) translation + world-z yaw gauge basis, D-06).
- `GatingResult` and `gate_acoustic_candidates` (Motion-Guided Ellipsoidal Gating
  with sign consistency, Doppler gate, and NLL tie-breaking, Spec §5.1).
- `SwfBackend`: bootstrapping, IRLS+LM solver with floored damping, `MARGIN_OLD` /
  `MARGIN_SECOND_NEW` marginalization with IMU re-chaining, 3-criterion plane-switch
  monitoring, and `partial_reset` (Spec §2, §4.1, §4.2, §5.1, §5.2, §9.1).

State tangent ordering (Decision Log D-05):
- Keyframe `k` offset `15 * k`: `[0..2] dphi, [3..5] dp, [6..8] dv, [9..11] dbg, [12..14] dba`.
- Global offset `15 * W`: `[0..1] dxi_pi, [2] dd, [3] ddt`.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from copy import deepcopy
from dataclasses import dataclass, replace

import numpy as np
from scipy.linalg import cho_factor, cho_solve

from dista_research.chirp import speed_of_sound_mps
from dista_research.imu_preintegration import ImuPreintegrationResult
from dista_research.planar_homography import (
    decompose_homography_malis_vargas,
    estimate_homography_ransac,
)
from dista_research.so3 import (
    exp_so3,
    gauge_invariant_distance_sigma,
    gravity_aligned_rotation,
    log_so3,
    plane_boxminus,
    plane_boxplus,
    s2_tangent_basis,
    skew,
    wall_distance_and_jacobian,
)
from dista_research.swf_acoustic_factor import (
    cauchy_loss_and_weight,
    compute_acoustic_variance_s2,
    evaluate_acoustic_factor,
    huber_loss_and_weight,
)
from dista_research.swf_config import (
    AcousticCandidate,
    AcousticPacket,
    Float64Array,
    KeyframeInput,
    MarginStrategy,
    PlaneState,
    PoseState,
    ResetReason,
    SwfConfig,
    SwfEstimate,
    VisualObservation,
)
from dista_research.swf_imu_factor import evaluate_imu_factor, rechain_imu_preintegration
from dista_research.swf_visual_factor import (
    compute_visual_covariance_norm,
    evaluate_visual_factor,
)
from dista_research.vio_config import InitializationConfig

__all__ = [
    "GatingResult",
    "PriorFactor",
    "SwfBackend",
    "build_gauge_nullspace",
    "gate_acoustic_candidates",
    "marginalize_schur_fej",
]

_STATE_KEYFRAME_DIM: int = 15
_STATE_GLOBAL_DIM: int = 4
_EIGEN_PINV_REL_FLOOR: float = 1.0e-14
_EIGEN_REL_NOISE_FLOOR: float = 1.0e-13
_EIGEN_COND_THRESHOLD: float = 1.0e12
_COV_VAR_MIN_CLAMP: float = 1.0e-10
_MIN_INNOVATION_VAR_S2: float = 1.0e-18
_MIN_PRED_REDUCTION: float = 1.0e-18
_LM_LAMBDA_MIN: float = 1.0e-9
_LM_LAMBDA_MAX: float = 1.0e12
_DEFAULT_RESET_D_PRIOR_SIGMA_M: float = 0.05
_MIN_BOOTSTRAP_D_PRIOR_SIGMA_M: float = 0.02
_DEFAULT_FALLBACK_POS_SIGMA_M: float = 0.05
_DEFAULT_FALLBACK_ROT_SIGMA_RAD: float = 0.05
_DEFAULT_FALLBACK_VEL_SIGMA_MPS: float = 0.2
_DEFAULT_FALLBACK_BG_SIGMA_RAD_S: float = 0.02
_DEFAULT_FALLBACK_BA_SIGMA_M_S2: float = 0.2
_DEFAULT_FALLBACK_D_SIGMA_M: float = 0.10


@dataclass(frozen=True)
class PriorFactor:
    """Linearized FEJ marginalization / anchor prior factor (Spec §5.2)."""

    lambda_p: Float64Array
    g_p: Float64Array
    h_p: Float64Array
    r_p0: Float64Array
    eigenvalues: Float64Array
    num_zeroed: int
    lin_frame_ids: tuple[int, ...]
    lin_states: tuple[PoseState, ...]
    lin_plane: PlaneState | None
    lin_dt_clock_s: float | None
    includes_global: bool = True


@dataclass(frozen=True)
class GatingResult:
    """Result of Motion-Guided Ellipsoidal Gating for one acoustic packet (Spec §5.1)."""

    accepted: bool
    candidate_idx: int
    tau_echo_s: float
    psr: float
    radial_vel_mps: float
    variance_s2: float
    innovation_s2: float
    mahalanobis_sq: float
    nll: float
    reject_reason: str


@dataclass
class _WindowFrame:
    frame_id: int
    timestamp_boottime_ns: int
    is_keyframe: bool
    state: PoseState
    gyro_at_kf_rad_s: Float64Array


@dataclass
class _ImuLink:
    frame_i_id: int
    frame_j_id: int
    preint: ImuPreintegrationResult


@dataclass
class _VisualLink:
    frame_i_id: int
    frame_j_id: int
    obs: VisualObservation


@dataclass
class _AcousticLink:
    frame_k_id: int
    packet: AcousticPacket
    dt_ak_s: float
    gyro_meas_rad_s: Float64Array
    candidate: AcousticCandidate
    variance_s2: float


@dataclass(frozen=True)
class _SystemEval:
    cost: float
    hessian: Float64Array
    gradient: Float64Array
    chi2_dof: float
    visual_inliers: int
    acoustic_accepted: int


def _copy_state(state: PoseState) -> PoseState:
    return PoseState(
        rotation_wb=state.rotation_wb.copy(),
        position_w_m=state.position_w_m.copy(),
        velocity_w_m_s=state.velocity_w_m_s.copy(),
        gyro_bias_rad_s=state.gyro_bias_rad_s.copy(),
        acc_bias_m_s2=state.acc_bias_m_s2.copy(),
    )


def _copy_plane(plane: PlaneState) -> PlaneState:
    return PlaneState(
        normal_w=plane.normal_w.copy(),
        basis_bn=plane.basis_bn.copy(),
        d_m=float(plane.d_m),
    )


def _safe_sym_solve(mat: Float64Array, rhs: Float64Array, svd_eps: float) -> Float64Array:
    """Solve symmetric PSD system `mat @ x = rhs` via Cholesky with eigh pinv fallback."""
    sym = 0.5 * (mat + mat.T)
    evals, evecs = np.linalg.eigh(sym)
    min_eval = float(evals[0])
    max_eval = float(evals[-1])
    tol = max(svd_eps * 1.0e-4, _EIGEN_PINV_REL_FLOOR, max(0.0, max_eval) * _EIGEN_REL_NOISE_FLOOR)
    if min_eval > tol and max_eval / min_eval < _EIGEN_COND_THRESHOLD:
        try:
            factor = cho_factor(sym, lower=True, check_finite=False)
            sol: Float64Array = np.asarray(
                cho_solve(factor, rhs, check_finite=False), dtype=np.float64
            )
            if np.all(np.isfinite(sol)):
                return sol
        except np.linalg.LinAlgError:
            pass

    keep = evals > tol
    if not np.any(keep):
        return np.zeros_like(rhs, dtype=np.float64)
    u_keep = evecs[:, keep]
    inv_e = 1.0 / evals[keep]
    if rhs.ndim == 1:
        res: Float64Array = u_keep @ (inv_e * (u_keep.T @ rhs))
        return res
    res2: Float64Array = u_keep @ (inv_e[:, None] * (u_keep.T @ rhs))
    return res2


def _sym_inv_and_nullspace(mat: Float64Array, min_eval: float) -> tuple[Float64Array, Float64Array]:
    """Return pseudoinverse and the exact discarded information eigenspace."""
    sym = 0.5 * (mat + mat.T)
    evals, evecs = np.linalg.eigh(sym)
    eff_min = max(min_eval, max(0.0, float(evals[-1])) * _EIGEN_REL_NOISE_FLOOR)
    keep = evals > eff_min
    if not np.any(keep):
        return np.zeros_like(sym, dtype=np.float64), evecs
    u_keep = evecs[:, keep]
    inv_e = 1.0 / evals[keep]
    inv_mat: Float64Array = (u_keep * inv_e[None, :]) @ u_keep.T
    return 0.5 * (inv_mat + inv_mat.T), evecs[:, ~keep]


def _safe_sym_inv(mat: Float64Array, min_eval: float) -> Float64Array:
    return _sym_inv_and_nullspace(mat, min_eval)[0]


def _safe_info_from_cov(cov: Float64Array, min_eval: float = _EIGEN_PINV_REL_FLOOR) -> Float64Array:
    """Invert a symmetric covariance matrix into an information matrix safely."""
    if cov.shape == (2, 2):
        a = float(cov[0, 0])
        b = 0.5 * (float(cov[0, 1]) + float(cov[1, 0]))
        d = float(cov[1, 1])
        det = a * d - b * b
        if a > min_eval and d > min_eval and det > min_eval * max(a, d, min_eval):
            inv_det = 1.0 / det
            return np.array([[d * inv_det, -b * inv_det], [-b * inv_det, a * inv_det]])
    return _safe_sym_inv(cov, min_eval)


def _state_boxminus(state_hat: PoseState, state_bar: PoseState) -> Float64Array:
    """Compute 15D tangent difference `state_hat (-) state_bar` in D-05 ordering."""
    dphi = log_so3(state_bar.rotation_wb.T @ state_hat.rotation_wb)
    dp = state_hat.position_w_m - state_bar.position_w_m
    dv = state_hat.velocity_w_m_s - state_bar.velocity_w_m_s
    dbg = state_hat.gyro_bias_rad_s - state_bar.gyro_bias_rad_s
    dba = state_hat.acc_bias_m_s2 - state_bar.acc_bias_m_s2
    return np.concatenate((dphi, dp, dv, dbg, dba))


def _state_boxplus(state: PoseState, dx: Float64Array) -> PoseState:
    """Apply 15D right-perturbation retraction `state (+) dx` in D-05 ordering."""
    return PoseState(
        rotation_wb=state.rotation_wb @ exp_so3(dx[0:3]),
        position_w_m=state.position_w_m + dx[3:6],
        velocity_w_m_s=state.velocity_w_m_s + dx[6:9],
        gyro_bias_rad_s=state.gyro_bias_rad_s + dx[9:12],
        acc_bias_m_s2=state.acc_bias_m_s2 + dx[12:15],
    )


def marginalize_schur_fej(
    lambda_full: Float64Array,
    g_full: Float64Array,
    m_dim: int,
    svd_eps: float,
) -> tuple[Float64Array, Float64Array, Float64Array, Float64Array, Float64Array, int]:
    """Schur complement marginalization with strict eigenvalue nullspace truncation (Spec §5.2).

    Partitions indices `[0:m_dim]` (marginalized) and `[m_dim:]` (kept), computes
    `Lambda_p = Lambda_rr - Lambda_rm @ Lambda_mm^+ @ Lambda_mr` and
    `g_p = g_r - Lambda_rm @ Lambda_mm^+ @ g_m`, symmetrizes, drops eigenmodes with
    `eval < svd_eps`, and factorizes into `(H_p, r_p0)` so `H_p^T @ H_p == Lambda_p_trunc`
    and `H_p^T @ r_p0 == g_p_trunc`.
    """
    lam = np.asarray(lambda_full, dtype=np.float64)
    g = np.asarray(g_full, dtype=np.float64)
    if lam.ndim != 2 or lam.shape[0] != lam.shape[1]:
        raise ValueError("lambda_full must be a square 2D array")
    dim = lam.shape[0]
    if g.shape != (dim,):
        raise ValueError(f"g_full must have shape ({dim},)")
    if not (0 <= m_dim < dim):
        raise ValueError(f"m_dim must satisfy 0 <= m_dim < {dim}")
    if not math.isfinite(svd_eps) or svd_eps <= 0.0:
        raise ValueError("svd_eps must be finite and positive")
    if not (np.all(np.isfinite(lam)) and np.all(np.isfinite(g))):
        raise ValueError("lambda_full and g_full must be finite")

    lam_sym = 0.5 * (lam + lam.T)
    r_dim = dim - m_dim
    if m_dim == 0:
        lambda_p = lam_sym.copy()
        g_p = g.copy()
    else:
        l_mm = lam_sym[:m_dim, :m_dim]
        l_mr = lam_sym[:m_dim, m_dim:]
        l_rm = l_mr.T
        l_rr = lam_sym[m_dim:, m_dim:]
        g_m = g[:m_dim]
        g_r = g[m_dim:]

        x_mat = _safe_sym_solve(l_mm, l_mr, svd_eps)
        y_vec = _safe_sym_solve(l_mm, g_m, svd_eps)
        lambda_p = l_rr - l_rm @ x_mat
        lambda_p = 0.5 * (lambda_p + lambda_p.T)
        g_p = g_r - l_rm @ y_vec

    evals, evecs = np.linalg.eigh(lambda_p)
    eff_eps = max(svd_eps, max(0.0, float(evals[-1])) * _EIGEN_REL_NOISE_FLOOR)
    keep = evals >= eff_eps
    num_zeroed = int(np.sum(~keep))

    if np.any(keep):
        evals_keep = evals[keep]
        sqrt_e = np.sqrt(evals_keep)
        u_keep = evecs[:, keep]
        h_p: Float64Array = sqrt_e[:, None] * u_keep.T
        r_p0: Float64Array = (u_keep.T @ g_p) / sqrt_e
        lambda_p_trunc: Float64Array = h_p.T @ h_p
        lambda_p_trunc = 0.5 * (lambda_p_trunc + lambda_p_trunc.T)
        g_p_trunc: Float64Array = h_p.T @ r_p0
    else:
        h_p = np.zeros((0, r_dim), dtype=np.float64)
        r_p0 = np.zeros((0,), dtype=np.float64)
        lambda_p_trunc = np.zeros((r_dim, r_dim), dtype=np.float64)
        g_p_trunc = np.zeros((r_dim,), dtype=np.float64)

    return lambda_p_trunc, g_p_trunc, h_p, r_p0, evals, num_zeroed


def build_gauge_nullspace(
    states: Sequence[PoseState],
    plane: PlaneState,
) -> Float64Array:
    """Build `(15*W + 4, 4)` basis for the 3D translation + 1D world-z yaw nullspace (D-06)."""
    w = len(states)
    if w == 0:
        raise ValueError("states must be non-empty")
    dim = _STATE_KEYFRAME_DIM * w + _STATE_GLOBAL_DIM
    null_mat = np.zeros((dim, 4), dtype=np.float64)
    off_g = _STATE_KEYFRAME_DIM * w
    e_z = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    n_w = plane.normal_w
    b_n = plane.basis_bn

    # Columns 0..2: global 3D translation (dp_k = e_a, dd = n^T e_a).
    eye3 = np.eye(3, dtype=np.float64)
    for k in range(w):
        off_k = _STATE_KEYFRAME_DIM * k
        null_mat[off_k + 3 : off_k + 6, 0:3] = eye3
    null_mat[off_g + 2, 0:3] = n_w

    # Column 3: global 1D yaw around world z-axis (left-mult Exp(eps e_z)).
    for k, st in enumerate(states):
        off_k = _STATE_KEYFRAME_DIM * k
        null_mat[off_k : off_k + 3, 3] = st.rotation_wb.T @ e_z
        null_mat[off_k + 3 : off_k + 6, 3] = np.cross(e_z, st.position_w_m)
        null_mat[off_k + 6 : off_k + 9, 3] = np.cross(e_z, st.velocity_w_m_s)
    null_mat[off_g : off_g + 2, 3] = b_n.T @ np.cross(e_z, n_w)

    return null_mat


def _rejected_gating(
    reject_reason: str,
    *,
    candidate_idx: int = -1,
    tau_echo_s: float = 0.0,
    psr: float = 0.0,
    radial_vel_mps: float = 0.0,
    variance_s2: float = math.inf,
    innovation_s2: float = math.inf,
    mahalanobis_sq: float = math.inf,
    nll: float = math.inf,
) -> GatingResult:
    return GatingResult(
        accepted=False,
        candidate_idx=candidate_idx,
        tau_echo_s=tau_echo_s,
        psr=psr,
        radial_vel_mps=radial_vel_mps,
        variance_s2=variance_s2,
        innovation_s2=innovation_s2,
        mahalanobis_sq=mahalanobis_sq,
        nll=nll,
        reject_reason=reject_reason,
    )


def gate_acoustic_candidates(
    state_k: PoseState,
    plane: PlaneState,
    dt_clock_s: float,
    p_sub: Float64Array,
    packet: AcousticPacket,
    dt_ak_s: float,
    gyro_meas_rad_s: Float64Array,
    prev_accepted_tau_s: float | None,
    prev_accepted_dt_s: float | None,
    cfg: SwfConfig,
) -> GatingResult:
    """Motion-Guided Ellipsoidal Gating with sign, Doppler, and NLL tie-break (Spec §5.1).

    `p_sub` must have shape `(19, 19)` ordered as
    `[dphi(3), dp(3), dv(3), dbg(3), dba(3), dxi_pi(2), dd(1), ddt(1)]`.
    """
    p_arr = np.asarray(p_sub, dtype=np.float64)
    if p_arr.shape != (19, 19) or not np.all(np.isfinite(p_arr)):
        raise ValueError("p_sub must be a finite (19, 19) covariance matrix")

    if not packet.is_unclipped:
        return _rejected_gating("CLIPPED")
    if not packet.candidates:
        return _rejected_gating("NO_CANDIDATES")

    v_r = float(np.dot(plane.normal_w, state_k.velocity_w_m_s))
    check_sign = (
        abs(v_r) > cfg.v_sign_deadzone_mps
        and prev_accepted_tau_s is not None
        and prev_accepted_dt_s is not None
        and prev_accepted_dt_s > 0.0
    )

    best_accepted: GatingResult | None = None
    best_rejected_valid: GatingResult | None = None
    fallback_reason = "LOW_PSR"
    zero3 = np.zeros((1, 3), dtype=np.float64)

    for idx, cand in enumerate(packet.candidates):
        var_s2 = compute_acoustic_variance_s2(
            cand.tau_echo_s,
            cand.psr,
            packet.is_unclipped,
            packet.temperature_c,
            cfg,
        )
        if not math.isfinite(var_s2):
            continue

        eval_a = evaluate_acoustic_factor(
            state_k,
            plane,
            dt_clock_s,
            cand.tau_echo_s,
            dt_ak_s,
            gyro_meas_rad_s,
            packet.temperature_c,
            cfg,
        )
        if not eval_a.valid:
            if fallback_reason == "LOW_PSR":
                fallback_reason = "INVALID_FACTOR"
            continue

        j_vec = np.hstack(
            (
                eval_a.j_phi_k,
                eval_a.j_p_k,
                eval_a.j_v_k,
                eval_a.j_bg_k,
                zero3,
                eval_a.j_xi_pi,
                eval_a.j_d,
                eval_a.j_dt,
            )
        )
        innov_s2 = max(float((j_vec @ p_arr @ j_vec.T)[0, 0]) + var_s2, _MIN_INNOVATION_VAR_S2)
        maha2 = (eval_a.residual * eval_a.residual) / innov_s2
        nll = 0.5 * math.log(innov_s2) + 0.5 * maha2

        reject_reason = ""
        if maha2 > cfg.gating_chi2_threshold:
            reject_reason = "MAHA_GATE"
        elif check_sign and prev_accepted_tau_s is not None:
            delta_tau = cand.tau_echo_s - prev_accepted_tau_s
            if abs(delta_tau) > 0.0 and (delta_tau * (-v_r) < 0.0):
                reject_reason = "SIGN_MISMATCH"
        if not reject_reason and abs(cand.radial_vel_mps - v_r) > cfg.v_doppler_gate_mps:
            reject_reason = "DOPPLER_GATE"

        if reject_reason:
            cand_rej = _rejected_gating(
                reject_reason,
                candidate_idx=idx,
                tau_echo_s=cand.tau_echo_s,
                psr=cand.psr,
                radial_vel_mps=cand.radial_vel_mps,
                variance_s2=var_s2,
                innovation_s2=innov_s2,
                mahalanobis_sq=maha2,
                nll=nll,
            )
            if best_rejected_valid is None or maha2 < best_rejected_valid.mahalanobis_sq:
                best_rejected_valid = cand_rej
        else:
            cand_acc = GatingResult(
                accepted=True,
                candidate_idx=idx,
                tau_echo_s=cand.tau_echo_s,
                psr=cand.psr,
                radial_vel_mps=cand.radial_vel_mps,
                variance_s2=var_s2,
                innovation_s2=innov_s2,
                mahalanobis_sq=maha2,
                nll=nll,
                reject_reason="",
            )
            if best_accepted is None or nll < best_accepted.nll:
                best_accepted = cand_acc

    if best_accepted is not None:
        return best_accepted
    if best_rejected_valid is not None:
        return best_rejected_valid
    return _rejected_gating(fallback_reason)


def _propagate_cov_imu(
    p_prev_19: Float64Array,
    state_i: PoseState,
    preint: ImuPreintegrationResult,
) -> Float64Array:
    """Propagate `(x_i[15], pi[3], dt[1])` covariance forward through IMU preintegration."""
    r_i = state_i.rotation_wb
    dt = float(preint.dt_ij_s)
    dbg = state_i.gyro_bias_rad_s - preint.bg_bar_rad_s
    dba = state_i.acc_bias_m_s2 - preint.ba_bar_m_s2

    dp_corr = preint.delta_p_m + preint.j_p_bg @ dbg + preint.j_p_ba @ dba
    dv_corr = preint.delta_v_m_s + preint.j_v_bg @ dbg + preint.j_v_ba @ dba
    dr_corr = preint.delta_r @ exp_so3(preint.j_r_bg @ dbg)

    eye3 = np.eye(3, dtype=np.float64)
    f_mat = np.eye(19, dtype=np.float64)
    # D-05: [dphi(0:3), dp(3:6), dv(6:9), dbg(9:12), dba(12:15), dxi(15:17), dd(17), dt(18)]
    f_mat[0:3, 0:3] = dr_corr.T
    f_mat[0:3, 9:12] = preint.j_r_bg
    f_mat[3:6, 0:3] = -r_i @ skew(dp_corr)
    f_mat[3:6, 6:9] = dt * eye3
    f_mat[3:6, 9:12] = r_i @ preint.j_p_bg
    f_mat[3:6, 12:15] = r_i @ preint.j_p_ba
    f_mat[6:9, 0:3] = -r_i @ skew(dv_corr)
    f_mat[6:9, 9:12] = r_i @ preint.j_v_bg
    f_mat[6:9, 12:15] = r_i @ preint.j_v_ba

    # Map preint.covariance_15x15 ([dphi, dv, dp, dbg, dba]) into world-frame D-05 ordering.
    g_map = np.zeros((15, 15), dtype=np.float64)
    g_map[0:3, 0:3] = eye3
    g_map[3:6, 6:9] = r_i
    g_map[6:9, 3:6] = r_i
    g_map[9:12, 9:12] = eye3
    g_map[12:15, 12:15] = eye3

    q_d05 = g_map @ preint.covariance_15x15 @ g_map.T
    p_pred: Float64Array = f_mat @ p_prev_19 @ f_mat.T
    p_pred[:15, :15] += q_d05
    return 0.5 * (p_pred + p_pred.T)


def _select_best_sonar_candidate(
    packet: AcousticPacket | None,
    cfg: SwfConfig,
) -> tuple[AcousticCandidate, float, float] | None:
    """Return `(best_cand, c_mps, var_s2)` choosing highest-PSR valid echo, or None."""
    if packet is None or not packet.is_unclipped or not packet.candidates:
        return None
    t_eff = (
        cfg.temp_default_c
        if (packet.temperature_c is None or not math.isfinite(packet.temperature_c))
        else packet.temperature_c
    )
    c_mps = speed_of_sound_mps(t_eff)
    if not math.isfinite(c_mps) or c_mps <= 0.0:
        return None

    best_cand: AcousticCandidate | None = None
    best_var = math.inf
    for cand in packet.candidates:
        var_s2 = compute_acoustic_variance_s2(
            cand.tau_echo_s,
            cand.psr,
            packet.is_unclipped,
            packet.temperature_c,
            cfg,
        )
        if not math.isfinite(var_s2):
            continue
        if best_cand is None or cand.psr > best_cand.psr:
            best_cand = cand
            best_var = var_s2
    if best_cand is None:
        return None
    return best_cand, c_mps, best_var


class SwfBackend:
    """Sliding-Window Factor Graph (SWF) backend with strict FEJ Schur marginalization."""

    def __init__(self, cfg: SwfConfig | None = None) -> None:
        self.cfg: SwfConfig = cfg if cfg is not None else SwfConfig()
        self._initialized: bool = False
        self._window: list[_WindowFrame] = []
        self._imu_links: list[_ImuLink] = []
        self._visual_links: list[_VisualLink] = []
        self._acoustic_links: list[_AcousticLink] = []
        self._plane: PlaneState | None = None
        self._dt_clock_s: float = 0.0
        self._prior: PriorFactor | None = None
        self._fej_states: dict[int, PoseState] = {}
        self._fej_plane: PlaneState | None = None
        self._fej_dt_clock_s: float | None = None
        self._last_cov: Float64Array | None = None
        self._last_nullspace: Float64Array | None = None
        self._last_estimate: SwfEstimate | None = None
        self._last_valid_distance: tuple[float, float] | None = None
        self._prev_accepted_tau_s: float | None = None
        self._prev_accepted_t_ns: int | None = None
        self._last_seen_acoustic_t_ns: int | None = None
        self._vis_fail_count: int = 0
        self._sonar_fail_count: int = 0
        self._chi2_fail_count: int = 0
        self._last_sonar_jump_sign: int = 0
        self._last_sonar_jump_m: float = 0.0

    @property
    def initialized(self) -> bool:
        return self._initialized

    @property
    def window_len(self) -> int:
        return len(self._window)

    @property
    def states(self) -> tuple[PoseState, ...]:
        return tuple(_copy_state(wf.state) for wf in self._window)

    @property
    def frame_ids(self) -> tuple[int, ...]:
        return tuple(wf.frame_id for wf in self._window)

    @property
    def plane(self) -> PlaneState | None:
        return None if self._plane is None else _copy_plane(self._plane)

    @property
    def dt_clock_s(self) -> float:
        return self._dt_clock_s

    @property
    def prior(self) -> PriorFactor | None:
        return self._prior

    @property
    def last_covariance(self) -> Float64Array | None:
        return None if self._last_cov is None else self._last_cov.copy()

    @property
    def fej_states(self) -> dict[int, PoseState]:
        return {k: _copy_state(v) for k, v in self._fej_states.items()}

    @property
    def fej_plane(self) -> PlaneState | None:
        return None if self._fej_plane is None else _copy_plane(self._fej_plane)

    @property
    def fej_dt_clock_s(self) -> float | None:
        return self._fej_dt_clock_s

    @property
    def last_estimate(self) -> SwfEstimate | None:
        return self._last_estimate

    def _build_initial_anchor_prior(
        self,
        frame_id: int,
        state: PoseState,
        plane: PlaneState,
        dt_clock_s: float,
        *,
        normal_prior_sigma_rad: float | None,
        d_prior_sigma_m: float,
    ) -> PriorFactor:
        """Build 19x19 initial anchor prior locking gauge (p_0, yaw_0), dt, and optional plane."""
        dim = _STATE_KEYFRAME_DIM + _STATE_GLOBAL_DIM
        lambda_p = np.zeros((dim, dim), dtype=np.float64)
        e_z = np.array([0.0, 0.0, 1.0], dtype=np.float64)

        # World-z yaw anchor in body right-perturbation tangent space.
        u_yaw = state.rotation_wb.T @ e_z
        w_yaw = 1.0 / (self.cfg.gauge_yaw_sigma_rad * self.cfg.gauge_yaw_sigma_rad)
        lambda_p[0:3, 0:3] = w_yaw * np.outer(u_yaw, u_yaw)

        # 3D position gauge anchor.
        w_pos = 1.0 / (self.cfg.gauge_pos_sigma_m * self.cfg.gauge_pos_sigma_m)
        lambda_p[3:6, 3:6] = w_pos * np.eye(3, dtype=np.float64)

        # Optional plane normal tangent prior (large for textureless / fallback init).
        if normal_prior_sigma_rad is not None and normal_prior_sigma_rad > 0.0:
            w_n = 1.0 / (normal_prior_sigma_rad * normal_prior_sigma_rad)
            lambda_p[15:17, 15:17] = w_n * np.eye(2, dtype=np.float64)

        # Initial metric offset prior.
        if d_prior_sigma_m > 0.0:
            lambda_p[17, 17] = 1.0 / (d_prior_sigma_m * d_prior_sigma_m)

        # Weak clock-offset prior (Spec §4.1).
        lambda_p[18, 18] = 1.0 / (self.cfg.sigma_dt_prior_s * self.cfg.sigma_dt_prior_s)

        g_p = np.zeros(dim, dtype=np.float64)
        lam_trunc, g_trunc, h_p, r_p0, evals, num_zeroed = marginalize_schur_fej(
            lambda_p, g_p, m_dim=0, svd_eps=self.cfg.fej_svd_eps
        )
        return PriorFactor(
            lambda_p=lam_trunc,
            g_p=g_trunc,
            h_p=h_p,
            r_p0=r_p0,
            eigenvalues=evals,
            num_zeroed=num_zeroed,
            lin_frame_ids=(frame_id,),
            lin_states=(_copy_state(state),),
            lin_plane=_copy_plane(plane),
            lin_dt_clock_s=float(dt_clock_s),
            includes_global=True,
        )

    def _update_information_covariance(self, information: Float64Array) -> None:
        self._last_cov, self._last_nullspace = _sym_inv_and_nullspace(
            information, max(self.cfg.fej_svd_eps, _EIGEN_PINV_REL_FLOOR)
        )

    def _fresh_acoustic_packet(self, packet: AcousticPacket | None) -> AcousticPacket | None:
        if packet is None or packet.timestamp_boottime_ns < 0:
            return None
        if (
            self._last_seen_acoustic_t_ns is not None
            and packet.timestamp_boottime_ns <= self._last_seen_acoustic_t_ns
        ):
            return None
        self._last_seen_acoustic_t_ns = packet.timestamp_boottime_ns
        return packet

    def _compute_wall_distance_output(
        self,
        state_k: PoseState,
        plane: PlaneState,
        cov: Float64Array,
        k_idx: int,
        n_win: int,
    ) -> tuple[float, float, bool]:
        off_k = _STATE_KEYFRAME_DIM * k_idx
        off_g = _STATE_KEYFRAME_DIM * n_win
        idx9 = [
            off_k,
            off_k + 1,
            off_k + 2,
            off_k + 3,
            off_k + 4,
            off_k + 5,
            off_g,
            off_g + 1,
            off_g + 2,
        ]
        d_perp_m, j_d_perp = wall_distance_and_jacobian(
            state_k.rotation_wb,
            state_k.position_w_m,
            self.cfg.p_bc_m,
            plane.normal_w,
            plane.basis_bn,
            plane.d_m,
        )
        p_sub_9 = cov[np.ix_(idx9, idx9)]
        sigma_d_m = gauge_invariant_distance_sigma(j_d_perp, p_sub_9)
        assert self._last_nullspace is not None
        # A pseudoinverse ignores null modes. A distance with any material
        # projection onto those modes is not observable. Use the existing
        # relative eigen noise floor on squared projection (dimensionless).
        projected = j_d_perp @ self._last_nullspace[idx9, :]
        valid = bool(np.sum(projected**2) <= _EIGEN_REL_NOISE_FLOOR * np.sum(j_d_perp**2))
        if valid:
            self._last_valid_distance = (d_perp_m, sigma_d_m)
        elif self._last_valid_distance is not None:
            return *self._last_valid_distance, False
        return d_perp_m, sigma_d_m, valid

    def _reset_failure_counters(self) -> None:
        self._vis_fail_count = 0
        self._sonar_fail_count = 0
        self._chi2_fail_count = 0
        self._last_sonar_jump_sign = 0
        self._last_sonar_jump_m = 0.0

    def initialize_static(
        self,
        init_state: PoseState,
        init_plane: PlaneState,
        t_ns: int,
        frame_id: int = 0,
        *,
        init_dt_clock_s: float = 0.0,
        normal_prior_sigma_rad: float | None = None,
        d_prior_sigma_m: float = 0.05,
    ) -> SwfEstimate:
        """Initialize the SWF backend with an explicit state, plane, and gauge anchor prior."""
        if t_ns < 0 or frame_id < 0:
            raise ValueError("Initial frame ID and timestamp must be non-negative")
        if not math.isfinite(init_dt_clock_s):
            raise ValueError("init_dt_clock_s must be finite")
        if normal_prior_sigma_rad is not None and (
            not math.isfinite(normal_prior_sigma_rad) or normal_prior_sigma_rad <= 0.0
        ):
            raise ValueError("normal_prior_sigma_rad must be finite and positive when set")
        if not math.isfinite(d_prior_sigma_m) or d_prior_sigma_m <= 0.0:
            raise ValueError("d_prior_sigma_m must be finite and positive")

        st = _copy_state(init_state)
        pl = _copy_plane(init_plane)
        self._window = [
            _WindowFrame(
                frame_id=int(frame_id),
                timestamp_boottime_ns=int(t_ns),
                is_keyframe=True,
                state=st,
                gyro_at_kf_rad_s=np.zeros(3, dtype=np.float64),
            )
        ]
        self._imu_links = []
        self._visual_links = []
        self._acoustic_links = []
        self._plane = pl
        self._dt_clock_s = float(init_dt_clock_s)
        self._fej_states = {}
        self._fej_plane = None
        self._fej_dt_clock_s = None
        self._prev_accepted_tau_s = None
        self._prev_accepted_t_ns = None
        self._last_seen_acoustic_t_ns = None
        self._last_estimate = None
        self._last_valid_distance = None
        self._reset_failure_counters()

        self._prior = self._build_initial_anchor_prior(
            int(frame_id),
            st,
            pl,
            self._dt_clock_s,
            normal_prior_sigma_rad=normal_prior_sigma_rad,
            d_prior_sigma_m=d_prior_sigma_m,
        )
        self._update_information_covariance(self._prior.lambda_p)
        assert self._last_cov is not None
        self._initialized = True

        d_perp_m, sigma_d_m, distance_valid = self._compute_wall_distance_output(
            st, pl, self._last_cov, k_idx=0, n_win=1
        )
        est = SwfEstimate(
            initialized=True,
            timestamp_boottime_ns=int(t_ns),
            state=_copy_state(st),
            plane=_copy_plane(pl),
            dt_clock_s=self._dt_clock_s,
            d_perp_m=d_perp_m,
            sigma_d_m=sigma_d_m,
            distance_valid=distance_valid,
            chi2_dof=0.0,
            num_lm_iters=0,
            acoustic_accepted=False,
            visual_inliers=0,
            margin_strategy="MARGIN_OLD",
            reset_triggered=False,
            reset_reason="NONE",
            window_len=1,
        )
        self._last_estimate = est
        return est

    def bootstrap_from_observations(
        self,
        acc_samples: Sequence[Float64Array] | Float64Array,
        gyro_samples: Sequence[Float64Array] | Float64Array,
        vis_obs: Sequence[VisualObservation],
        d_r_cj_ci_imu: Float64Array,
        fx_px: float,
        fy_px: float,
        sonar_packet: AcousticPacket | None,
        t_ns: int,
        frame_id: int = 0,
        *,
        seed: int = 0,
    ) -> tuple[bool, SwfEstimate | None]:
        """Bootstrap inertial pose and wall plane from initial sensor observations (Spec §4.1)."""
        acc = np.asarray(acc_samples, dtype=np.float64)
        gyro = np.asarray(gyro_samples, dtype=np.float64)
        r_imu = np.asarray(d_r_cj_ci_imu, dtype=np.float64)
        if acc.ndim != 2 or acc.shape[1] != 3 or acc.shape[0] == 0:
            return False, None
        if gyro.ndim != 2 or gyro.shape[1] != 3 or gyro.shape[0] == 0:
            return False, None
        if r_imu.shape != (3, 3) or not np.all(np.isfinite(r_imu)):
            return False, None
        if not (np.all(np.isfinite(acc)) and np.all(np.isfinite(gyro))):
            return False, None
        if not (math.isfinite(fx_px) and fx_px > 0.0 and math.isfinite(fy_px) and fy_px > 0.0):
            return False, None

        acc_mean = np.mean(acc, axis=0)
        if float(np.linalg.norm(acc_mean)) <= 1.0e-6:
            return False, None
        gyro_mean = np.mean(gyro, axis=0)

        sonar_sel = _select_best_sonar_candidate(sonar_packet, self.cfg)
        if sonar_sel is None:
            return False, None
        best_cand, c_mps, var_s2 = sonar_sel

        r_0 = gravity_aligned_rotation(acc_mean)
        p_0 = np.zeros(3, dtype=np.float64)
        v_0 = np.zeros(3, dtype=np.float64)
        ba_0 = np.zeros(3, dtype=np.float64)
        r_c0 = r_0 @ self.cfg.r_bc

        # ADR-002 §1: fronto-parallel fallback n_0 = +R_C0 e_3 with large tangent prior.
        n_0 = r_c0[:, 2].copy()
        n_0 /= float(np.linalg.norm(n_0))
        normal_prior_sigma_rad: float | None = self.cfg.init_normal_prior_sigma_rad

        init_cfg = InitializationConfig()
        textured = [obs for obs in vis_obs if obs.lambda_min >= self.cfg.lambda_th]
        if len(textured) >= init_cfg.init_min_inliers:
            ui = np.vstack([obs.u_bar_i for obs in textured])
            uj = np.vstack([obs.u_bar_j for obs in textured])
            ones = np.ones((ui.shape[0], 1), dtype=np.float64)
            rot_hom = (r_imu @ np.hstack((ui, ones)).T).T
            pos_z = rot_hom[:, 2] > 1.0e-6
            if int(np.sum(pos_z)) >= init_cfg.init_min_inliers:
                ui_t = ui[pos_z]
                uj_t = uj[pos_z]
                u_rot = rot_hom[pos_z, 0:2] / rot_hom[pos_z, 2:3]
                f_eff = math.sqrt(fx_px * fy_px)
                med_parallax_px = float(np.median(np.linalg.norm(uj_t - u_rot, axis=1) * f_eff))
                if med_parallax_px >= init_cfg.init_min_parallax_px:
                    ransac = estimate_homography_ransac(
                        ui_t, uj_t, fx_px, fy_px, init_cfg, seed=seed
                    )
                    if (
                        ransac.valid
                        and ransac.num_inliers >= init_cfg.init_min_inliers
                        and ransac.inlier_ratio >= init_cfg.init_min_inlier_ratio
                    ):
                        decomp = decompose_homography_malis_vargas(
                            ransac.homography,
                            ui_t[ransac.inlier_mask],
                            r_imu,
                            init_cfg,
                        )
                        if decomp.valid:
                            d_est_m = 0.5 * c_mps * best_cand.tau_echo_s
                            t_est_m = float(np.linalg.norm(decomp.t_over_d)) * d_est_m
                            if t_est_m >= self.cfg.init_min_translation_m:
                                n_cand = r_c0 @ decomp.n_ci
                                n_cand /= float(np.linalg.norm(n_cand))
                                n_0 = n_cand
                                normal_prior_sigma_rad = None

        p_a0 = p_0 + r_0 @ self.cfg.p_ba_m
        d_0 = 0.5 * c_mps * best_cand.tau_echo_s + float(np.dot(n_0, p_a0))
        plane_0 = PlaneState(normal_w=n_0, basis_bn=s2_tangent_basis(n_0), d_m=d_0)
        state_0 = PoseState(
            rotation_wb=r_0,
            position_w_m=p_0,
            velocity_w_m_s=v_0,
            gyro_bias_rad_s=gyro_mean,
            acc_bias_m_s2=ba_0,
        )
        d_prior_sigma_m = max(0.5 * c_mps * math.sqrt(var_s2), _MIN_BOOTSTRAP_D_PRIOR_SIGMA_M)
        est = self.initialize_static(
            state_0,
            plane_0,
            t_ns,
            frame_id=frame_id,
            init_dt_clock_s=0.0,
            normal_prior_sigma_rad=normal_prior_sigma_rad,
            d_prior_sigma_m=d_prior_sigma_m,
        )
        return True, est

    def _predict_state_from_imu(
        self,
        prev_state: PoseState,
        preint: ImuPreintegrationResult | None,
    ) -> PoseState:
        if preint is None or not preint.imu_valid or preint.dt_ij_s <= 0.0:
            return _copy_state(prev_state)
        r_i = prev_state.rotation_wb
        p_i = prev_state.position_w_m
        v_i = prev_state.velocity_w_m_s
        bg_i = prev_state.gyro_bias_rad_s
        ba_i = prev_state.acc_bias_m_s2
        dt = float(preint.dt_ij_s)
        g_w = self.cfg.imu.gravity_world_m_s2

        dbg = bg_i - preint.bg_bar_rad_s
        dba = ba_i - preint.ba_bar_m_s2
        dr_corr = preint.delta_r @ exp_so3(preint.j_r_bg @ dbg)
        dv_corr = preint.delta_v_m_s + preint.j_v_bg @ dbg + preint.j_v_ba @ dba
        dp_corr = preint.delta_p_m + preint.j_p_bg @ dbg + preint.j_p_ba @ dba

        return PoseState(
            rotation_wb=r_i @ dr_corr,
            position_w_m=p_i + v_i * dt + 0.5 * g_w * dt * dt + r_i @ dp_corr,
            velocity_w_m_s=v_i + g_w * dt + r_i @ dv_corr,
            gyro_bias_rad_s=bg_i.copy(),
            acc_bias_m_s2=ba_i.copy(),
        )

    def _predicted_gating_cov_19(
        self,
        prev_frame: _WindowFrame,
        preint: ImuPreintegrationResult | None,
    ) -> Float64Array:
        if self._last_cov is not None and self._window:
            n_prev = len(self._window)
            off_last = _STATE_KEYFRAME_DIM * (n_prev - 1)
            off_g = _STATE_KEYFRAME_DIM * n_prev
            idx19 = list(range(off_last, off_last + _STATE_KEYFRAME_DIM)) + list(
                range(off_g, off_g + _STATE_GLOBAL_DIM)
            )
            p_prev_19 = self._last_cov[np.ix_(idx19, idx19)]
            if preint is not None and preint.imu_valid and preint.dt_ij_s > 0.0:
                return _propagate_cov_imu(p_prev_19, prev_frame.state, preint)
            return 0.5 * (p_prev_19 + p_prev_19.T)

        diag_var = np.concatenate(
            (
                np.full(3, _DEFAULT_FALLBACK_ROT_SIGMA_RAD**2, dtype=np.float64),
                np.full(3, _DEFAULT_FALLBACK_POS_SIGMA_M**2, dtype=np.float64),
                np.full(3, _DEFAULT_FALLBACK_VEL_SIGMA_MPS**2, dtype=np.float64),
                np.full(3, _DEFAULT_FALLBACK_BG_SIGMA_RAD_S**2, dtype=np.float64),
                np.full(3, _DEFAULT_FALLBACK_BA_SIGMA_M_S2**2, dtype=np.float64),
                np.full(2, self.cfg.init_normal_prior_sigma_rad**2, dtype=np.float64),
                np.array([_DEFAULT_FALLBACK_D_SIGMA_M**2], dtype=np.float64),
                np.array([self.cfg.sigma_dt_prior_s**2], dtype=np.float64),
            )
        )
        return np.diag(diag_var)

    def _assemble_system(
        self,
        frame_ids: Sequence[int],
        states_map: dict[int, PoseState],
        plane: PlaneState,
        dt_clock_s: float,
        imu_links: Sequence[_ImuLink],
        vis_links: Sequence[_VisualLink],
        acou_links: Sequence[_AcousticLink],
        prior: PriorFactor | None,
        *,
        include_prior: bool = True,
        fej_states: dict[int, PoseState] | None = None,
        fej_plane: PlaneState | None = None,
        fej_dt_clock_s: float | None = None,
    ) -> _SystemEval:
        w = len(frame_ids)
        dim = _STATE_KEYFRAME_DIM * w + _STATE_GLOBAL_DIM
        off_g = _STATE_KEYFRAME_DIM * w
        idx_map = {fid: _STATE_KEYFRAME_DIM * k for k, fid in enumerate(frame_ids)}

        hessian = np.zeros((dim, dim), dtype=np.float64)
        gradient = np.zeros(dim, dtype=np.float64)
        cost = 0.0
        meas_chi2 = 0.0
        meas_dof = 0
        visual_inliers = 0
        acoustic_accepted = 0

        fej_s = self._fej_states if fej_states is None else fej_states
        fej_p = self._fej_plane if fej_plane is None else fej_plane
        fej_dt = self._fej_dt_clock_s if fej_dt_clock_s is None else fej_dt_clock_s

        # 1. Prior factor (FEJ linearized).
        if include_prior and prior is not None and prior.h_p.shape[0] > 0:
            p_indices: list[int] = []
            dx_parts: list[Float64Array] = []
            valid_prior = True
            for fid, lin_st in zip(prior.lin_frame_ids, prior.lin_states, strict=True):
                if fid not in idx_map:
                    valid_prior = False
                    break
                off = idx_map[fid]
                p_indices.extend(range(off, off + _STATE_KEYFRAME_DIM))
                dx_parts.append(_state_boxminus(states_map[fid], lin_st))
            if valid_prior and prior.includes_global:
                if prior.lin_plane is None or prior.lin_dt_clock_s is None:
                    valid_prior = False
                else:
                    p_indices.extend(range(off_g, off_g + _STATE_GLOBAL_DIM))
                    dxi_pi, dd = plane_boxminus(
                        prior.lin_plane.normal_w,
                        prior.lin_plane.basis_bn,
                        prior.lin_plane.d_m,
                        plane.normal_w,
                        plane.d_m,
                    )
                    ddt = dt_clock_s - prior.lin_dt_clock_s
                    dx_parts.append(np.array([dxi_pi[0], dxi_pi[1], dd, ddt], dtype=np.float64))
            if valid_prior:
                dx_p = np.concatenate(dx_parts)
                r_p = prior.r_p0 + prior.h_p @ dx_p
                cost += float(np.dot(r_p, r_p))
                hp = prior.h_p
                idx_arr = np.asarray(p_indices, dtype=np.intp)
                hessian[np.ix_(idx_arr, idx_arr)] += hp.T @ hp
                gradient[idx_arr] += hp.T @ r_p

        # 2. IMU factors (15D, un-robustified Gaussian).
        g_w = self.cfg.imu.gravity_world_m_s2
        for imu_lnk in imu_links:
            if imu_lnk.frame_i_id not in idx_map or imu_lnk.frame_j_id not in idx_map:
                continue
            if not imu_lnk.preint.imu_valid or imu_lnk.preint.dt_ij_s <= 0.0:
                continue
            ev_i = evaluate_imu_factor(
                states_map[imu_lnk.frame_i_id],
                states_map[imu_lnk.frame_j_id],
                imu_lnk.preint,
                g_w,
                fej_state_i=fej_s.get(imu_lnk.frame_i_id),
                fej_state_j=fej_s.get(imu_lnk.frame_j_id),
            )
            info_imu = _safe_info_from_cov(imu_lnk.preint.covariance_15x15)
            r_imu = ev_i.residual
            s_imu = float(r_imu @ info_imu @ r_imu)
            if not math.isfinite(s_imu):
                continue
            cost += s_imu
            meas_chi2 += s_imu
            meas_dof += 15

            off_i = idx_map[imu_lnk.frame_i_id]
            off_j = idx_map[imu_lnk.frame_j_id]
            j_blk_i = np.hstack((ev_i.j_phi_i, ev_i.j_p_i, ev_i.j_v_i, ev_i.j_bg_i, ev_i.j_ba_i))
            j_blk_j = np.hstack((ev_i.j_phi_j, ev_i.j_p_j, ev_i.j_v_j, ev_i.j_bg_j, ev_i.j_ba_j))
            j_pair = np.hstack((j_blk_i, j_blk_j))
            idx_pair = np.concatenate(
                (
                    np.arange(off_i, off_i + _STATE_KEYFRAME_DIM, dtype=np.intp),
                    np.arange(off_j, off_j + _STATE_KEYFRAME_DIM, dtype=np.intp),
                )
            )
            wj = info_imu @ j_pair
            hessian[np.ix_(idx_pair, idx_pair)] += j_pair.T @ wj
            gradient[idx_pair] += wj.T @ r_imu

        # 3. Visual Homography factors (2D, Huber IRLS).
        for vis_lnk in vis_links:
            if vis_lnk.frame_i_id not in idx_map or vis_lnk.frame_j_id not in idx_map:
                continue
            obs = vis_lnk.obs
            if obs.lambda_min < self.cfg.lambda_th:
                continue
            if obs.covariance_2x2 is not None:
                cov_2 = obs.covariance_2x2
            else:
                cov_opt = compute_visual_covariance_norm(
                    obs.lambda_min, obs.fx_px, obs.fy_px, self.cfg
                )
                if cov_opt is None:
                    continue
                cov_2 = cov_opt
            ev_v = evaluate_visual_factor(
                states_map[vis_lnk.frame_i_id],
                states_map[vis_lnk.frame_j_id],
                plane,
                obs.u_bar_i,
                obs.u_bar_j,
                self.cfg,
                fej_state_i=fej_s.get(vis_lnk.frame_i_id),
                fej_state_j=fej_s.get(vis_lnk.frame_j_id),
                fej_plane=fej_p,
            )
            if not ev_v.valid:
                continue
            info_v = _safe_info_from_cov(cov_2, min_eval=1.0e-18)
            r_v = ev_v.residual
            s_v = float(r_v @ info_v @ r_v)
            if not math.isfinite(s_v):
                continue
            rho_v, w_irls_v = huber_loss_and_weight(s_v, self.cfg.huber_delta)
            cost += rho_v
            meas_chi2 += s_v
            meas_dof += 2
            visual_inliers += 1

            off_i = idx_map[vis_lnk.frame_i_id]
            off_j = idx_map[vis_lnk.frame_j_id]
            j_v = np.hstack(
                (ev_v.j_phi_i, ev_v.j_p_i, ev_v.j_phi_j, ev_v.j_p_j, ev_v.j_xi_pi, ev_v.j_d)
            )
            idx_v = np.array(
                [
                    off_i,
                    off_i + 1,
                    off_i + 2,
                    off_i + 3,
                    off_i + 4,
                    off_i + 5,
                    off_j,
                    off_j + 1,
                    off_j + 2,
                    off_j + 3,
                    off_j + 4,
                    off_j + 5,
                    off_g,
                    off_g + 1,
                    off_g + 2,
                ],
                dtype=np.intp,
            )
            w_eff_v = w_irls_v * info_v
            wj_v = w_eff_v @ j_v
            hessian[np.ix_(idx_v, idx_v)] += j_v.T @ wj_v
            gradient[idx_v] += wj_v.T @ r_v

        # 4. Acoustic image-source factors (1D, Cauchy IRLS).
        for acou_lnk in acou_links:
            if acou_lnk.frame_k_id not in idx_map:
                continue
            if not math.isfinite(acou_lnk.variance_s2) or acou_lnk.variance_s2 <= 0.0:
                continue
            ev_a = evaluate_acoustic_factor(
                states_map[acou_lnk.frame_k_id],
                plane,
                dt_clock_s,
                acou_lnk.candidate.tau_echo_s,
                acou_lnk.dt_ak_s,
                acou_lnk.gyro_meas_rad_s,
                acou_lnk.packet.temperature_c,
                self.cfg,
                fej_state_k=fej_s.get(acou_lnk.frame_k_id),
                fej_plane=fej_p,
                fej_dt_clock_s=fej_dt,
            )
            if not ev_a.valid:
                continue
            r_a = ev_a.residual
            s_a = (r_a * r_a) / acou_lnk.variance_s2
            if not math.isfinite(s_a):
                continue
            rho_a, w_irls_a = cauchy_loss_and_weight(s_a, self.cfg.cauchy_delta)
            cost += rho_a
            meas_chi2 += s_a
            meas_dof += 1
            acoustic_accepted += 1

            off_k = idx_map[acou_lnk.frame_k_id]
            j_a = np.hstack(
                (
                    ev_a.j_phi_k,
                    ev_a.j_p_k,
                    ev_a.j_v_k,
                    ev_a.j_bg_k,
                    ev_a.j_xi_pi,
                    ev_a.j_d,
                    ev_a.j_dt,
                )
            ).reshape(-1)
            idx_a = np.array(
                [
                    off_k,
                    off_k + 1,
                    off_k + 2,
                    off_k + 3,
                    off_k + 4,
                    off_k + 5,
                    off_k + 6,
                    off_k + 7,
                    off_k + 8,
                    off_k + 9,
                    off_k + 10,
                    off_k + 11,
                    off_g,
                    off_g + 1,
                    off_g + 2,
                    off_g + 3,
                ],
                dtype=np.intp,
            )
            w_eff_a = w_irls_a / acou_lnk.variance_s2
            hessian[np.ix_(idx_a, idx_a)] += w_eff_a * np.outer(j_a, j_a)
            gradient[idx_a] += (w_eff_a * r_a) * j_a

        hessian = 0.5 * (hessian + hessian.T)
        chi2_dof = (meas_chi2 / float(meas_dof)) if meas_dof > 0 else 0.0
        return _SystemEval(
            cost=cost,
            hessian=hessian,
            gradient=gradient,
            chi2_dof=chi2_dof,
            visual_inliers=visual_inliers,
            acoustic_accepted=acoustic_accepted,
        )

    def _retract_window(
        self,
        frame_ids: Sequence[int],
        states_map: dict[int, PoseState],
        plane: PlaneState,
        dt_clock_s: float,
        dx: Float64Array,
    ) -> tuple[dict[int, PoseState], PlaneState, float]:
        new_states: dict[int, PoseState] = {}
        for k, fid in enumerate(frame_ids):
            off = _STATE_KEYFRAME_DIM * k
            new_states[fid] = _state_boxplus(states_map[fid], dx[off : off + _STATE_KEYFRAME_DIM])
        off_g = _STATE_KEYFRAME_DIM * len(frame_ids)
        n_new, b_new, d_new = plane_boxplus(
            plane.normal_w,
            plane.basis_bn,
            plane.d_m,
            dx[off_g : off_g + 2],
            float(dx[off_g + 2]),
        )
        new_plane = PlaneState(normal_w=n_new, basis_bn=b_new, d_m=d_new)
        new_dt = float(dt_clock_s + dx[off_g + 3])
        return new_states, new_plane, new_dt

    def _solve_lm(self) -> tuple[_SystemEval, int]:
        assert self._plane is not None
        frame_ids = [wf.frame_id for wf in self._window]
        states_map = {wf.frame_id: _copy_state(wf.state) for wf in self._window}
        plane = _copy_plane(self._plane)
        dt_clock_s = self._dt_clock_s

        cur = self._assemble_system(
            frame_ids,
            states_map,
            plane,
            dt_clock_s,
            self._imu_links,
            self._visual_links,
            self._acoustic_links,
            self._prior,
        )
        lam = self.cfg.lm_init_lambda
        num_iters = 0

        for it in range(self.cfg.lm_max_iters):
            diag_damped = np.maximum(np.diag(cur.hessian), self.cfg.lm_damp_floor)
            a_mat = cur.hessian + lam * np.diag(diag_damped)
            dx = _safe_sym_solve(a_mat, -cur.gradient, self.cfg.fej_svd_eps)
            if not np.all(np.isfinite(dx)):
                lam = min(lam * 10.0, _LM_LAMBDA_MAX)
                num_iters = it + 1
                continue

            step_norm = float(np.linalg.norm(dx))
            cand_states, cand_plane, cand_dt = self._retract_window(
                frame_ids, states_map, plane, dt_clock_s, dx
            )
            cand_eval = self._assemble_system(
                frame_ids,
                cand_states,
                cand_plane,
                cand_dt,
                self._imu_links,
                self._visual_links,
                self._acoustic_links,
                self._prior,
            )
            pred_red = float(-np.dot(cur.gradient, dx) - 0.5 * np.dot(dx, cur.hessian @ dx))
            num_iters = it + 1
            # Reject trial steps that artificially reduce cost by dropping active factors
            # behind the camera (cheirality collapse) or behind the wall plane.
            factors_preserved = (
                cand_eval.visual_inliers >= cur.visual_inliers
                and cand_eval.acoustic_accepted >= cur.acoustic_accepted
            )
            if math.isfinite(cand_eval.cost) and factors_preserved and cand_eval.cost < cur.cost:
                rho = (cur.cost - cand_eval.cost) / max(pred_red, _MIN_PRED_REDUCTION)
                states_map = cand_states
                plane = cand_plane
                dt_clock_s = cand_dt
                cur = cand_eval
                scale = max(1.0 / 3.0, 1.0 - (2.0 * rho - 1.0) ** 3)
                lam = max(lam * scale, _LM_LAMBDA_MIN)
                if step_norm < self.cfg.lm_step_tol:
                    break
            else:
                lam = min(lam * 10.0, _LM_LAMBDA_MAX)
                if step_norm < self.cfg.lm_step_tol:
                    break

        for wf in self._window:
            wf.state = states_map[wf.frame_id]
        self._plane = plane
        self._dt_clock_s = dt_clock_s
        return cur, num_iters

    def _marginalize_old(self) -> None:
        """Schur-complement marginalization of the oldest keyframe with strict FEJ (Spec §5.2)."""
        assert self._plane is not None
        if len(self._window) < 2:
            return
        marg_frame = self._window[0]
        marg_id = marg_frame.frame_id
        states_map = {wf.frame_id: wf.state for wf in self._window}

        marg_imu = [
            lnk for lnk in self._imu_links if lnk.frame_i_id == marg_id or lnk.frame_j_id == marg_id
        ]
        marg_vis = [
            lnk
            for lnk in self._visual_links
            if lnk.frame_i_id == marg_id or lnk.frame_j_id == marg_id
        ]
        marg_acou = [lnk for lnk in self._acoustic_links if lnk.frame_k_id == marg_id]

        kept_set: set[int] = set()
        if self._prior is not None:
            for fid in self._prior.lin_frame_ids:
                if fid != marg_id and fid in states_map:
                    kept_set.add(fid)
        for imu_lnk in marg_imu:
            for fid in (imu_lnk.frame_i_id, imu_lnk.frame_j_id):
                if fid != marg_id and fid in states_map:
                    kept_set.add(fid)
        for vis_lnk in marg_vis:
            for fid in (vis_lnk.frame_i_id, vis_lnk.frame_j_id):
                if fid != marg_id and fid in states_map:
                    kept_set.add(fid)

        kept_ids = [wf.frame_id for wf in self._window[1:] if wf.frame_id in kept_set]
        sub_frame_ids = [marg_id, *kept_ids]

        # Lock First-Estimates Jacobian (FEJ) linearization points once per coupled variable.
        if marg_id not in self._fej_states:
            self._fej_states[marg_id] = _copy_state(marg_frame.state)
        for fid in kept_ids:
            if fid not in self._fej_states:
                self._fej_states[fid] = _copy_state(states_map[fid])
        if self._fej_plane is None:
            self._fej_plane = _copy_plane(self._plane)
        if self._fej_dt_clock_s is None:
            self._fej_dt_clock_s = float(self._dt_clock_s)

        sub_eval = self._assemble_system(
            sub_frame_ids,
            states_map,
            self._plane,
            self._dt_clock_s,
            marg_imu,
            marg_vis,
            marg_acou,
            self._prior,
            include_prior=self._prior is not None,
            fej_states=self._fej_states,
            fej_plane=self._fej_plane,
            fej_dt_clock_s=self._fej_dt_clock_s,
        )

        lam_p, g_p, h_p, r_p0, evals, num_zeroed = marginalize_schur_fej(
            sub_eval.hessian,
            sub_eval.gradient,
            m_dim=_STATE_KEYFRAME_DIM,
            svd_eps=self.cfg.fej_svd_eps,
        )

        # Shift r_p0 from current estimate X_hat_r to frozen FEJ point X_bar_r:
        # r_p(X_r) = [r_p0 - H_p (X_hat_r (-) X_bar_r)] + H_p (X_r (-) X_bar_r).
        dx_parts = [_state_boxminus(states_map[fid], self._fej_states[fid]) for fid in kept_ids]
        dxi_pi, dd = plane_boxminus(
            self._fej_plane.normal_w,
            self._fej_plane.basis_bn,
            self._fej_plane.d_m,
            self._plane.normal_w,
            self._plane.d_m,
        )
        ddt = self._dt_clock_s - self._fej_dt_clock_s
        dx_parts.append(np.array([dxi_pi[0], dxi_pi[1], dd, ddt], dtype=np.float64))
        dx_hat_bar = np.concatenate(dx_parts)
        r_p0_bar = r_p0 - h_p @ dx_hat_bar if h_p.shape[0] > 0 else r_p0
        g_p_bar = (h_p.T @ r_p0_bar) if h_p.shape[0] > 0 else g_p

        self._prior = PriorFactor(
            lambda_p=lam_p,
            g_p=g_p_bar,
            h_p=h_p,
            r_p0=r_p0_bar,
            eigenvalues=evals,
            num_zeroed=num_zeroed,
            lin_frame_ids=tuple(kept_ids),
            lin_states=tuple(_copy_state(self._fej_states[fid]) for fid in kept_ids),
            lin_plane=_copy_plane(self._fej_plane),
            lin_dt_clock_s=float(self._fej_dt_clock_s),
            includes_global=True,
        )

        self._window.pop(0)
        self._fej_states.pop(marg_id, None)
        self._imu_links = [
            lnk
            for lnk in self._imu_links
            if lnk.frame_i_id != marg_id and lnk.frame_j_id != marg_id
        ]
        self._visual_links = [
            lnk
            for lnk in self._visual_links
            if lnk.frame_i_id != marg_id and lnk.frame_j_id != marg_id
        ]
        self._acoustic_links = [lnk for lnk in self._acoustic_links if lnk.frame_k_id != marg_id]

    def _marginalize_second_new(self) -> None:
        """Drop factors on `window[-2]` and re-chain IMU from `window[-3]` to `window[-1]`."""
        if len(self._window) < 3:
            self._marginalize_old()
            return
        drop_frame = self._window[-2]
        drop_id = drop_frame.frame_id
        if self._prior is not None and drop_id in self._prior.lin_frame_ids:
            self._marginalize_old()
            return

        prev_id = self._window[-3].frame_id
        next_id = self._window[-1].frame_id

        pre_ab: ImuPreintegrationResult | None = None
        pre_bc: ImuPreintegrationResult | None = None
        for lnk in self._imu_links:
            if lnk.frame_i_id == prev_id and lnk.frame_j_id == drop_id:
                pre_ab = lnk.preint
            elif lnk.frame_i_id == drop_id and lnk.frame_j_id == next_id:
                pre_bc = lnk.preint

        self._imu_links = [
            lnk
            for lnk in self._imu_links
            if lnk.frame_i_id != drop_id and lnk.frame_j_id != drop_id
        ]
        if pre_ab is not None and pre_bc is not None:
            chained = rechain_imu_preintegration(pre_ab, pre_bc, self.cfg.imu)
            self._imu_links.append(_ImuLink(frame_i_id=prev_id, frame_j_id=next_id, preint=chained))

        self._visual_links = [
            lnk
            for lnk in self._visual_links
            if lnk.frame_i_id != drop_id and lnk.frame_j_id != drop_id
        ]
        self._acoustic_links = [lnk for lnk in self._acoustic_links if lnk.frame_k_id != drop_id]
        self._fej_states.pop(drop_id, None)
        self._window.pop(-2)

    def _check_plane_switch(
        self,
        kf: KeyframeInput,
        gating: GatingResult | None,
        chi2_dof: float,
    ) -> ResetReason:
        """Evaluate 3-criterion plane-switch detector (Spec §4.2)."""
        assert self._plane is not None
        if kf.plane_switch_detected_frontend:
            return "FRONTEND_FLAG"

        # Criterion 1: visual inlier ratio drop (only on textured frames).
        has_textured = any(obs.lambda_min >= self.cfg.lambda_th for obs in kf.visual_observations)
        if has_textured and kf.inlier_ratio_model < self.cfg.reset_inlier_ratio:
            self._vis_fail_count += 1
        elif has_textured:
            self._vis_fail_count = 0
        if self._vis_fail_count >= self.cfg.reset_n_fail:
            return "VISUAL_INLIER_DROP"

        # Criterion 2: consistent clean sonar step jump failing Mahalanobis gate.
        if (
            kf.acoustic_packet is not None
            and kf.acoustic_packet.is_unclipped
            and gating is not None
        ):
            if gating.accepted:
                self._sonar_fail_count = 0
                self._last_sonar_jump_sign = 0
                self._last_sonar_jump_m = 0.0
            elif (
                gating.psr > self.cfg.psr_min
                and gating.mahalanobis_sq > self.cfg.gating_chi2_threshold
                and math.isfinite(gating.tau_echo_s)
                and gating.tau_echo_s > 0.0
            ):
                wf_k = self._window[-1]
                dt_ak_s = (
                    kf.acoustic_packet.timestamp_boottime_ns - kf.timestamp_boottime_ns
                ) * 1.0e-9
                ev_a = evaluate_acoustic_factor(
                    wf_k.state,
                    self._plane,
                    self._dt_clock_s,
                    gating.tau_echo_s,
                    dt_ak_s,
                    kf.gyro_at_kf_rad_s,
                    kf.acoustic_packet.temperature_c,
                    self.cfg,
                )
                if ev_a.valid:
                    t_eff = (
                        self.cfg.temp_default_c
                        if (
                            kf.acoustic_packet.temperature_c is None
                            or not math.isfinite(kf.acoustic_packet.temperature_c)
                        )
                        else kf.acoustic_packet.temperature_c
                    )
                    c_mps = speed_of_sound_mps(t_eff)
                    delta_d_hat = 0.5 * c_mps * ev_a.residual
                    sign = 1 if delta_d_hat >= 0.0 else -1
                    if (
                        self._sonar_fail_count > 0
                        and sign == self._last_sonar_jump_sign
                        and abs(delta_d_hat - self._last_sonar_jump_m)
                        < self.cfg.reset_sonar_jump_tol_m
                    ):
                        self._sonar_fail_count += 1
                    else:
                        self._sonar_fail_count = 1
                    self._last_sonar_jump_sign = sign
                    self._last_sonar_jump_m = delta_d_hat
                    if self._sonar_fail_count >= self.cfg.reset_n_fail:
                        return "SONAR_STEP_JUMP"

        # Criterion 3: normalized chi2/dof blowup.
        if chi2_dof > self.cfg.reset_chi2_dof:
            self._chi2_fail_count += 1
        else:
            self._chi2_fail_count = 0
        if self._chi2_fail_count >= self.cfg.reset_n_fail:
            return "CHI2_DOF_BLOWUP"

        return "NONE"

    def partial_reset(
        self,
        reason: ResetReason,
        sonar_packet: AcousticPacket | None = None,
        *,
        new_plane_override: PlaneState | None = None,
    ) -> None:
        """Apply a reset transactionally, preserving the last committed graph on failure."""
        snapshot = deepcopy(self.__dict__, {id(self.cfg): self.cfg})
        try:
            self._partial_reset(
                reason,
                self._fresh_acoustic_packet(sonar_packet),
                new_plane_override=new_plane_override,
            )
        except Exception:
            self.__dict__.update(snapshot)
            raise

    def _partial_reset(
        self,
        reason: ResetReason,
        sonar_packet: AcousticPacket | None = None,
        *,
        new_plane_override: PlaneState | None = None,
    ) -> None:
        """Reset plane and old window while preserving converged kinematics & dt (Spec §4.2)."""
        if not self._initialized or not self._window or self._plane is None:
            raise RuntimeError("SwfBackend must be initialized before partial_reset")

        _ = reason
        n_win = len(self._window)
        last_frame = self._window[-1]
        st_k = _copy_state(last_frame.state)
        dt_k = float(self._dt_clock_s)
        prev_plane = self._plane

        # Extract pre-reset 16x16 marginal covariance of (x_k[15], dt_clock[1]).
        off_k = _STATE_KEYFRAME_DIM * (n_win - 1)
        off_g = _STATE_KEYFRAME_DIM * n_win
        idx16 = [*range(off_k, off_k + _STATE_KEYFRAME_DIM), off_g + 3]

        lambda_keep_16 = np.zeros((16, 16), dtype=np.float64)
        if self._last_cov is not None and self._last_cov.shape == (
            off_g + _STATE_GLOBAL_DIM,
            off_g + _STATE_GLOBAL_DIM,
        ):
            p_keep = 0.5 * (
                self._last_cov[np.ix_(idx16, idx16)] + self._last_cov[np.ix_(idx16, idx16)].T
            )
            evals, evecs = np.linalg.eigh(p_keep)
            keep = evals > 1.0e-12
            if np.any(keep):
                clamped = np.maximum(evals[keep], _COV_VAR_MIN_CLAMP)
                inv_e = 1.0 / clamped
                u_keep = evecs[:, keep]
                lambda_keep_16 = (u_keep * inv_e[None, :]) @ u_keep.T
                lambda_keep_16 = 0.5 * (lambda_keep_16 + lambda_keep_16.T)

        # Guarantee gauge anchor (p_k, yaw_k) and weak dt prior remain full-rank post-reset.
        e_z = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        u_yaw = st_k.rotation_wb.T @ e_z
        w_yaw = 1.0 / (self.cfg.gauge_yaw_sigma_rad * self.cfg.gauge_yaw_sigma_rad)
        w_pos = 1.0 / (self.cfg.gauge_pos_sigma_m * self.cfg.gauge_pos_sigma_m)
        w_dt = 1.0 / (self.cfg.sigma_dt_prior_s * self.cfg.sigma_dt_prior_s)
        lambda_keep_16[0:3, 0:3] += w_yaw * np.outer(u_yaw, u_yaw)
        lambda_keep_16[3:6, 3:6] += w_pos * np.eye(3, dtype=np.float64)
        lambda_keep_16[15, 15] += w_dt

        # Re-initialize plane pi_0 (strictly decoupled from old plane).
        sonar_sel = _select_best_sonar_candidate(sonar_packet, self.cfg)
        if new_plane_override is not None:
            new_plane = _copy_plane(new_plane_override)
            d_prior_sigma_m = _DEFAULT_RESET_D_PRIOR_SIGMA_M
        else:
            r_c0 = st_k.rotation_wb @ self.cfg.r_bc
            n_0 = r_c0[:, 2].copy()
            n_0 /= float(np.linalg.norm(n_0))
            if sonar_sel is not None:
                best_cand, c_mps, var_s2 = sonar_sel
                p_a0 = st_k.position_w_m + st_k.rotation_wb @ self.cfg.p_ba_m
                d_0 = 0.5 * c_mps * best_cand.tau_echo_s + float(np.dot(n_0, p_a0))
                d_prior_sigma_m = max(
                    0.5 * c_mps * math.sqrt(var_s2), _MIN_BOOTSTRAP_D_PRIOR_SIGMA_M
                )
            else:
                p_c0 = st_k.position_w_m + st_k.rotation_wb @ self.cfg.p_bc_m
                prev_d_perp = prev_plane.d_m - float(np.dot(prev_plane.normal_w, p_c0))
                d_0 = max(prev_d_perp, self.cfg.z_min_m) + float(np.dot(n_0, p_c0))
                d_prior_sigma_m = _DEFAULT_FALLBACK_D_SIGMA_M
            new_plane = PlaneState(normal_w=n_0, basis_bn=s2_tangent_basis(n_0), d_m=d_0)

        dim_new = _STATE_KEYFRAME_DIM + _STATE_GLOBAL_DIM
        lam_new = np.zeros((dim_new, dim_new), dtype=np.float64)
        idx16_new = [*range(15), 18]
        lam_new[np.ix_(idx16_new, idx16_new)] = lambda_keep_16
        w_n = 1.0 / (self.cfg.init_normal_prior_sigma_rad * self.cfg.init_normal_prior_sigma_rad)
        lam_new[15:17, 15:17] = w_n * np.eye(2, dtype=np.float64)
        lam_new[17, 17] = 1.0 / (d_prior_sigma_m * d_prior_sigma_m)

        g_new = np.zeros(dim_new, dtype=np.float64)
        lam_trunc, g_trunc, h_p, r_p0, evals_new, num_zeroed = marginalize_schur_fej(
            lam_new, g_new, m_dim=0, svd_eps=self.cfg.fej_svd_eps
        )

        self._window = [
            _WindowFrame(
                frame_id=last_frame.frame_id,
                timestamp_boottime_ns=last_frame.timestamp_boottime_ns,
                is_keyframe=True,
                state=st_k,
                gyro_at_kf_rad_s=last_frame.gyro_at_kf_rad_s.copy(),
            )
        ]
        self._imu_links = []
        self._visual_links = []
        self._acoustic_links = []
        self._plane = new_plane
        self._dt_clock_s = dt_k
        self._fej_states = {}
        self._fej_plane = None
        self._fej_dt_clock_s = None
        self._prev_accepted_tau_s = None
        self._prev_accepted_t_ns = None
        self._reset_failure_counters()

        self._prior = PriorFactor(
            lambda_p=lam_trunc,
            g_p=g_trunc,
            h_p=h_p,
            r_p0=r_p0,
            eigenvalues=evals_new,
            num_zeroed=num_zeroed,
            lin_frame_ids=(last_frame.frame_id,),
            lin_states=(_copy_state(st_k),),
            lin_plane=_copy_plane(new_plane),
            lin_dt_clock_s=dt_k,
            includes_global=True,
        )
        self._update_information_covariance(lam_trunc)
        assert self._last_cov is not None
        d_perp_m, sigma_d_m, distance_valid = self._compute_wall_distance_output(
            st_k, new_plane, self._last_cov, k_idx=0, n_win=1
        )
        self._last_estimate = SwfEstimate(
            initialized=True,
            timestamp_boottime_ns=int(last_frame.timestamp_boottime_ns),
            state=_copy_state(st_k),
            plane=_copy_plane(new_plane),
            dt_clock_s=dt_k,
            d_perp_m=d_perp_m,
            sigma_d_m=sigma_d_m,
            distance_valid=distance_valid,
            chi2_dof=0.0,
            num_lm_iters=0,
            acoustic_accepted=False,
            visual_inliers=0,
            margin_strategy="MARGIN_OLD",
            reset_triggered=True,
            reset_reason=reason,
            window_len=1,
        )

    def process_keyframe(self, kf: KeyframeInput) -> SwfEstimate:
        """Ingest one frame/keyframe, gate sonar, solve IRLS+LM, check reset, and marginalize."""
        if not self._initialized or not self._window or self._plane is None:
            raise RuntimeError("SwfBackend must be initialized before process_keyframe")

        prev = self._window[-1]
        if kf.frame_id <= prev.frame_id:
            raise ValueError("Keyframe IDs must be strictly increasing")
        if kf.timestamp_boottime_ns <= prev.timestamp_boottime_ns:
            raise ValueError("Keyframe timestamps must be strictly increasing")
        if kf.acoustic_packet is not None and kf.acoustic_packet.timestamp_boottime_ns < 0:
            raise ValueError("Acoustic timestamp must be non-negative")
        preint = kf.imu_preint
        if preint is not None and preint.imu_valid:
            if not math.isfinite(preint.dt_ij_s) or preint.dt_ij_s <= 0.0:
                raise ValueError("Valid IMU preintegration requires positive finite duration")
            arrays = (
                preint.delta_r,
                preint.delta_v_m_s,
                preint.delta_p_m,
                preint.covariance_15x15,
                preint.covariance_9x9,
                preint.bg_bar_rad_s,
                preint.ba_bar_m_s2,
                preint.j_r_bg,
                preint.j_v_bg,
                preint.j_v_ba,
                preint.j_p_bg,
                preint.j_p_ba,
            )
            if not all(np.all(np.isfinite(a)) for a in arrays):
                raise ValueError("IMU preintegration contains non-finite values")
        snapshot = deepcopy(self.__dict__, {id(self.cfg): self.cfg})
        try:
            return self._process_keyframe(kf)
        except Exception:
            self.__dict__.update(snapshot)
            raise

    def _process_keyframe(self, kf: KeyframeInput) -> SwfEstimate:
        assert self._plane is not None
        prev_frame = self._window[-1]
        pred_state = self._predict_state_from_imu(prev_frame.state, kf.imu_preint)
        pred_cov_19 = self._predicted_gating_cov_19(prev_frame, kf.imu_preint)

        new_frame = _WindowFrame(
            frame_id=int(kf.frame_id),
            timestamp_boottime_ns=int(kf.timestamp_boottime_ns),
            is_keyframe=bool(kf.is_keyframe),
            state=pred_state,
            gyro_at_kf_rad_s=kf.gyro_at_kf_rad_s.copy(),
        )
        self._window.append(new_frame)

        # 1. Attach IMU preintegration link.
        if kf.imu_preint is not None and kf.imu_preint.imu_valid and kf.imu_preint.dt_ij_s > 0.0:
            self._imu_links.append(
                _ImuLink(
                    frame_i_id=prev_frame.frame_id,
                    frame_j_id=new_frame.frame_id,
                    preint=kf.imu_preint,
                )
            )

        # 2. Attach visual observations (filtered by lambda_th).
        window_id_set = {wf.frame_id for wf in self._window}
        ref_id = kf.ref_frame_id
        if ref_id is None and len(self._window) >= 2:
            ref_id = prev_frame.frame_id
        if ref_id is not None and ref_id in window_id_set and ref_id != new_frame.frame_id:
            for obs in kf.visual_observations:
                if obs.lambda_min >= self.cfg.lambda_th:
                    self._visual_links.append(
                        _VisualLink(frame_i_id=ref_id, frame_j_id=new_frame.frame_id, obs=obs)
                    )

        # 3. Motion-Guided Ellipsoidal Gating for acoustic packet.
        gating: GatingResult | None = None
        if (
            kf.acoustic_packet is not None
            and self._fresh_acoustic_packet(kf.acoustic_packet) is None
        ):
            kf = replace(kf, acoustic_packet=None)
        if kf.acoustic_packet is not None:
            dt_ak_s = (kf.acoustic_packet.timestamp_boottime_ns - kf.timestamp_boottime_ns) * 1.0e-9
            prev_dt_s = (
                (kf.acoustic_packet.timestamp_boottime_ns - self._prev_accepted_t_ns) * 1.0e-9
                if self._prev_accepted_t_ns is not None
                else None
            )
            gating = gate_acoustic_candidates(
                new_frame.state,
                self._plane,
                self._dt_clock_s,
                pred_cov_19,
                kf.acoustic_packet,
                dt_ak_s,
                kf.gyro_at_kf_rad_s,
                self._prev_accepted_tau_s,
                prev_dt_s,
                self.cfg,
            )
            if gating.accepted:
                cand = kf.acoustic_packet.candidates[gating.candidate_idx]
                self._acoustic_links.append(
                    _AcousticLink(
                        frame_k_id=new_frame.frame_id,
                        packet=kf.acoustic_packet,
                        dt_ak_s=dt_ak_s,
                        gyro_meas_rad_s=kf.gyro_at_kf_rad_s.copy(),
                        candidate=cand,
                        variance_s2=gating.variance_s2,
                    )
                )
                self._prev_accepted_tau_s = gating.tau_echo_s
                self._prev_accepted_t_ns = int(kf.acoustic_packet.timestamp_boottime_ns)

        # 4. IRLS + LM optimization with floored damping.
        solved, num_lm_iters = self._solve_lm()
        self._update_information_covariance(solved.hessian)

        # 5. Monitor 3-criterion Plane-Switch detection (Spec §4.2).
        reset_reason = self._check_plane_switch(kf, gating, solved.chi2_dof)
        reset_triggered = reset_reason != "NONE"
        margin_strategy: MarginStrategy = "MARGIN_OLD"

        if reset_triggered:
            self._partial_reset(reset_reason, kf.acoustic_packet)
        elif len(self._window) > self.cfg.window_size:
            if len(self._window) >= 3 and not self._window[-2].is_keyframe:
                margin_strategy = "MARGIN_SECOND_NEW"
                self._marginalize_second_new()
            else:
                margin_strategy = "MARGIN_OLD"
                self._marginalize_old()
            post_eval = self._assemble_system(
                [wf.frame_id for wf in self._window],
                {wf.frame_id: wf.state for wf in self._window},
                self._plane,
                self._dt_clock_s,
                self._imu_links,
                self._visual_links,
                self._acoustic_links,
                self._prior,
            )
            self._update_information_covariance(post_eval.hessian)

        assert self._plane is not None
        assert self._last_cov is not None
        out_frame = self._window[-1]
        d_perp_m, sigma_d_m, distance_valid = self._compute_wall_distance_output(
            out_frame.state,
            self._plane,
            self._last_cov,
            k_idx=len(self._window) - 1,
            n_win=len(self._window),
        )
        est = SwfEstimate(
            initialized=True,
            timestamp_boottime_ns=int(kf.timestamp_boottime_ns),
            state=_copy_state(out_frame.state),
            plane=_copy_plane(self._plane),
            dt_clock_s=self._dt_clock_s,
            d_perp_m=d_perp_m,
            sigma_d_m=sigma_d_m,
            distance_valid=distance_valid,
            chi2_dof=solved.chi2_dof,
            num_lm_iters=num_lm_iters,
            acoustic_accepted=bool(gating is not None and gating.accepted),
            visual_inliers=solved.visual_inliers,
            margin_strategy=margin_strategy,
            reset_triggered=reset_triggered,
            reset_reason=reset_reason,
            window_len=len(self._window),
        )
        self._last_estimate = est
        return est
