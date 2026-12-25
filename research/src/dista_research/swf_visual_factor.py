"""Module C Stage 1 Structureless Homography visual factor (Spec §3.2, §6.2, ADR-002)."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from dista_research.so3 import skew
from dista_research.swf_config import PlaneState, PoseState, SwfConfig

__all__ = [
    "Float64Array",
    "VisualFactorEval",
    "compute_visual_covariance_norm",
    "evaluate_visual_factor",
]

Float64Array = NDArray[np.float64]


@dataclass(frozen=True)
class VisualFactorEval:
    """2D normalized visual residual, 6 analytic Jacobian blocks, and cheirality metadata."""

    residual: Float64Array
    j_phi_i: Float64Array
    j_p_i: Float64Array
    j_phi_j: Float64Array
    j_p_j: Float64Array
    j_xi_pi: Float64Array
    j_d: Float64Array
    z_i_m: float
    p_cj_z_m: float
    valid: bool


@dataclass(frozen=True)
class _RayPlaneGeometry:
    r_i: Float64Array
    p_j: Float64Array
    r_j: Float64Array
    r_cj: Float64Array
    v_i: Float64Array
    denom: float
    z_i: float
    p_w: Float64Array
    p_cj_pt: Float64Array
    cz: float


def _invalid_eval(z_i_m: float = 0.0, p_cj_z_m: float = 0.0) -> VisualFactorEval:
    zero2 = np.zeros(2, dtype=np.float64)
    zero2_3 = np.zeros((2, 3), dtype=np.float64)
    zero2_2 = np.zeros((2, 2), dtype=np.float64)
    zero2_1 = np.zeros((2, 1), dtype=np.float64)
    return VisualFactorEval(
        residual=zero2,
        j_phi_i=zero2_3,
        j_p_i=zero2_3,
        j_phi_j=zero2_3,
        j_p_j=zero2_3,
        j_xi_pi=zero2_2,
        j_d=zero2_1,
        z_i_m=z_i_m if math.isfinite(z_i_m) else 0.0,
        p_cj_z_m=p_cj_z_m if math.isfinite(p_cj_z_m) else 0.0,
        valid=False,
    )


def _pose_is_finite(state: PoseState) -> bool:
    return bool(
        np.all(np.isfinite(state.rotation_wb))
        and np.all(np.isfinite(state.position_w_m))
        and np.all(np.isfinite(state.velocity_w_m_s))
        and np.all(np.isfinite(state.gyro_bias_rad_s))
        and np.all(np.isfinite(state.acc_bias_m_s2))
    )


def _plane_is_finite(plane: PlaneState) -> bool:
    return bool(
        np.all(np.isfinite(plane.normal_w))
        and np.all(np.isfinite(plane.basis_bn))
        and math.isfinite(plane.d_m)
    )


def _eval_ray_plane_geometry(
    state_i: PoseState,
    state_j: PoseState,
    plane: PlaneState,
    u_bar_i_hom: Float64Array,
    r_bc: Float64Array,
    p_bc: Float64Array,
    cfg: SwfConfig,
) -> _RayPlaneGeometry | None:
    r_i = state_i.rotation_wb
    p_i = state_i.position_w_m
    r_j = state_j.rotation_wb
    p_j = state_j.position_w_m
    n_w = plane.normal_w

    r_ci = r_i @ r_bc
    p_ci = p_i + r_i @ p_bc
    r_cj = r_j @ r_bc
    p_cj = p_j + r_j @ p_bc

    v_i = r_ci @ u_bar_i_hom
    denom = float(np.dot(n_w, v_i))
    if not math.isfinite(denom) or abs(denom) <= cfg.ray_normal_eps:
        return None

    d_ci = float(plane.d_m - float(np.dot(n_w, p_ci)))
    z_i = d_ci / denom
    if not math.isfinite(z_i) or z_i <= cfg.z_min_m:
        return None

    p_w = p_ci + z_i * v_i
    p_cj_pt = r_cj.T @ (p_w - p_cj)
    if not np.all(np.isfinite(p_cj_pt)):
        return None
    cz = float(p_cj_pt[2])
    if not math.isfinite(cz) or cz <= cfg.z_min_m:
        return None

    return _RayPlaneGeometry(
        r_i=r_i,
        p_j=p_j,
        r_j=r_j,
        r_cj=r_cj,
        v_i=v_i,
        denom=denom,
        z_i=z_i,
        p_w=p_w,
        p_cj_pt=p_cj_pt,
        cz=cz,
    )


def compute_visual_covariance_norm(
    lambda_min: float,
    fx_px: float,
    fy_px: float,
    cfg: SwfConfig,
) -> Float64Array | None:
    """Compute normalized 2x2 visual covariance per ADR-002 §2 and Spec §3.2 Eq. (85).

    Returns ``None`` when inputs are non-finite, focal lengths are non-positive,
    or ``lambda_min < cfg.lambda_th``.
    """
    if not (math.isfinite(lambda_min) and math.isfinite(fx_px) and math.isfinite(fy_px)):
        return None
    if fx_px <= 0.0 or fy_px <= 0.0 or lambda_min < cfg.lambda_th:
        return None

    scale = 1.0 + cfg.lambda_0 / lambda_min
    sx = cfg.sigma_px / fx_px
    sy = cfg.sigma_px / fy_px
    cov = np.diag(np.array([scale * sx * sx, scale * sy * sy], dtype=np.float64))
    if not np.all(np.isfinite(cov)):
        return None
    return cov


def evaluate_visual_factor(
    state_i: PoseState,
    state_j: PoseState,
    plane: PlaneState,
    u_bar_i: Float64Array,
    uv_bar_j: Float64Array,
    cfg: SwfConfig,
    *,
    fej_state_i: PoseState | None = None,
    fej_state_j: PoseState | None = None,
    fej_plane: PlaneState | None = None,
) -> VisualFactorEval:
    """Evaluate Structureless Homography residual and 6 analytic Jacobian blocks (Spec §3.2, §6.2).

    The residual is evaluated at the current ``(state_i, state_j, plane)`` while all
    6 analytic Jacobian blocks are evaluated at ``(fej_state_i or state_i,
    fej_state_j or state_j, fej_plane or plane)`` using the explicit parallel-transported
    tangent basis ``basis_bn``. Strict cheirality guards are enforced at both points.
    """
    u_i = np.asarray(u_bar_i, dtype=np.float64)
    uv_j = np.asarray(uv_bar_j, dtype=np.float64)
    if u_i.shape == (2,):
        u_bar_i_hom = np.array([float(u_i[0]), float(u_i[1]), 1.0], dtype=np.float64)
    elif u_i.shape == (3,):
        u_bar_i_hom = u_i
    else:
        raise ValueError("u_bar_i must have shape (2,) or (3,)")
    if uv_j.shape != (2,):
        raise ValueError("uv_bar_j must have shape (2,)")

    st_i_jac = state_i if fej_state_i is None else fej_state_i
    st_j_jac = state_j if fej_state_j is None else fej_state_j
    pl_jac = plane if fej_plane is None else fej_plane

    if not (
        np.all(np.isfinite(u_bar_i_hom))
        and np.all(np.isfinite(uv_j))
        and np.all(np.isfinite(cfg.r_bc))
        and np.all(np.isfinite(cfg.p_bc_m))
        and _pose_is_finite(state_i)
        and _pose_is_finite(state_j)
        and _plane_is_finite(plane)
        and _pose_is_finite(st_i_jac)
        and _pose_is_finite(st_j_jac)
        and _plane_is_finite(pl_jac)
    ):
        return _invalid_eval()

    r_bc = cfg.r_bc
    p_bc = cfg.p_bc_m

    geom_cur = _eval_ray_plane_geometry(state_i, state_j, plane, u_bar_i_hom, r_bc, p_bc, cfg)
    if geom_cur is None:
        return _invalid_eval()

    if fej_state_i is None and fej_state_j is None and fej_plane is None:
        geom_jac = geom_cur
    else:
        geom_jac_opt = _eval_ray_plane_geometry(
            st_i_jac, st_j_jac, pl_jac, u_bar_i_hom, r_bc, p_bc, cfg
        )
        if geom_jac_opt is None:
            return _invalid_eval()
        geom_jac = geom_jac_opt

    px_cur = float(geom_cur.p_cj_pt[0]) / geom_cur.cz
    py_cur = float(geom_cur.p_cj_pt[1]) / geom_cur.cz
    residual = np.array([float(uv_j[0]) - px_cur, float(uv_j[1]) - py_cur], dtype=np.float64)

    px_jac = float(geom_jac.p_cj_pt[0]) / geom_jac.cz
    py_jac = float(geom_jac.p_cj_pt[1]) / geom_jac.cz
    j_proj = (1.0 / geom_jac.cz) * np.array(
        [
            [1.0, 0.0, -px_jac],
            [0.0, 1.0, -py_jac],
        ],
        dtype=np.float64,
    )

    p_bi = p_bc + geom_jac.z_i * (r_bc @ u_bar_i_hom)
    pi_i = np.eye(3, dtype=np.float64) - (np.outer(geom_jac.v_i, pl_jac.normal_w) / geom_jac.denom)
    r_cj_t_vi = geom_jac.r_cj.T @ geom_jac.v_i
    b_n = pl_jac.basis_bn

    dp_dp_j = -geom_jac.r_cj.T
    dp_dphi_j = r_bc.T @ skew(geom_jac.r_j.T @ (geom_jac.p_w - geom_jac.p_j))
    dp_dp_i = geom_jac.r_cj.T @ pi_i
    dp_dphi_i = -geom_jac.r_cj.T @ pi_i @ geom_jac.r_i @ skew(p_bi)
    dp_dd = (r_cj_t_vi / geom_jac.denom).reshape(3, 1)
    dp_dxi_pi = -np.outer(r_cj_t_vi, geom_jac.p_w @ b_n) / geom_jac.denom

    return VisualFactorEval(
        residual=residual,
        j_phi_i=-j_proj @ dp_dphi_i,
        j_p_i=-j_proj @ dp_dp_i,
        j_phi_j=-j_proj @ dp_dphi_j,
        j_p_j=-j_proj @ dp_dp_j,
        j_xi_pi=-j_proj @ dp_dxi_pi,
        j_d=-j_proj @ dp_dd,
        z_i_m=geom_cur.z_i,
        p_cj_z_m=geom_cur.cz,
        valid=True,
    )
