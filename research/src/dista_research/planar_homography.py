"""Planar homography, Proposal §1.7 visual factor Jacobians, RANSAC, and Malis-Vargas SVD."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from dista_research.so3 import log_so3, s2_tangent_basis, skew
from dista_research.vio_config import InitializationConfig

Float64Array = NDArray[np.float64]
BoolArray = NDArray[np.bool_]


@dataclass(frozen=True)
class VisualFactorEvaluation:
    """2D normalized visual residual and all 6 analytic Jacobian blocks (Proposal §1.7)."""

    residual: Float64Array
    j_p_j: Float64Array
    j_phi_j: Float64Array
    j_p_i: Float64Array
    j_phi_i: Float64Array
    j_d: Float64Array
    j_xi_pi: Float64Array
    valid: bool


@dataclass(frozen=True)
class HomographyRansacResult:
    """Output of Hartley-normalized 4-point RANSAC homography estimation."""

    homography: Float64Array
    inlier_mask: BoolArray
    num_inliers: int
    inlier_ratio: float
    valid: bool


@dataclass(frozen=True)
class HomographyDecompositionResult:
    """Selected physical (R_CjCi, n_Ci, t_CjCi_over_d_Ci) solution from Malis-Vargas SVD."""

    r_cj_ci: Float64Array
    n_ci: Float64Array
    t_over_d: Float64Array
    rot_error_rad: float
    sigma_sep: float
    valid: bool


def compute_planar_homography(
    r_i: Float64Array,
    p_i: Float64Array,
    r_j: Float64Array,
    p_j: Float64Array,
    r_bc: Float64Array,
    p_bc: Float64Array,
    normal_w: Float64Array,
    d_m: float,
) -> Float64Array:
    """Compute plane-induced homography H_ji = R_CjCi + t_CjCi n_Ci^T / d_Ci (ADR-002 §1)."""
    r_ci = r_i @ r_bc
    p_ci = p_i + r_i @ p_bc
    r_cj = r_j @ r_bc
    p_cj = p_j + r_j @ p_bc

    r_cj_ci = r_cj.T @ r_ci
    t_cj_ci = r_cj.T @ (p_ci - p_cj)
    n_ci = r_ci.T @ normal_w
    d_ci = float(d_m - float(np.dot(normal_w, p_ci)))
    if not math.isfinite(d_ci) or abs(d_ci) <= 1e-12:
        raise ValueError("camera-to-plane distance d_ci must be finite and nonzero")
    return r_cj_ci + np.outer(t_cj_ci, n_ci) / d_ci


def evaluate_visual_residual_and_jacobians(
    r_i: Float64Array,
    p_i: Float64Array,
    r_j: Float64Array,
    p_j: Float64Array,
    r_bc: Float64Array,
    p_bc: Float64Array,
    normal_w: Float64Array,
    d_m: float,
    u_bar_i: Float64Array,
    uv_bar_j: Float64Array,
) -> VisualFactorEvaluation:
    """Evaluate Proposal §1.7 ray-plane visual residual and all 6 analytic Jacobian blocks."""
    zero2_3 = np.zeros((2, 3), dtype=np.float64)
    zero2_2 = np.zeros((2, 2), dtype=np.float64)
    zero2_1 = np.zeros((2, 1), dtype=np.float64)
    zero2 = np.zeros(2, dtype=np.float64)

    r_ci = r_i @ r_bc
    p_ci = p_i + r_i @ p_bc
    r_cj = r_j @ r_bc
    p_cj = p_j + r_j @ p_bc

    v_i = r_ci @ u_bar_i
    denom = float(np.dot(normal_w, v_i))
    if not math.isfinite(denom) or abs(denom) <= 1e-9:
        return VisualFactorEvaluation(
            residual=zero2,
            j_p_j=zero2_3,
            j_phi_j=zero2_3,
            j_p_i=zero2_3,
            j_phi_i=zero2_3,
            j_d=zero2_1,
            j_xi_pi=zero2_2,
            valid=False,
        )

    d_ci = float(d_m - float(np.dot(normal_w, p_ci)))
    z_i = d_ci / denom
    if not math.isfinite(z_i) or z_i <= 1e-6:
        return VisualFactorEvaluation(
            residual=zero2,
            j_p_j=zero2_3,
            j_phi_j=zero2_3,
            j_p_i=zero2_3,
            j_phi_i=zero2_3,
            j_d=zero2_1,
            j_xi_pi=zero2_2,
            valid=False,
        )

    p_w = p_ci + z_i * v_i
    p_cj_pt = r_cj.T @ (p_w - p_cj)
    cz = float(p_cj_pt[2])
    if not math.isfinite(cz) or cz <= 1e-6:
        return VisualFactorEvaluation(
            residual=zero2,
            j_p_j=zero2_3,
            j_phi_j=zero2_3,
            j_p_i=zero2_3,
            j_phi_i=zero2_3,
            j_d=zero2_1,
            j_xi_pi=zero2_2,
            valid=False,
        )

    px_proj = float(p_cj_pt[0]) / cz
    py_proj = float(p_cj_pt[1]) / cz
    residual = np.array(
        [float(uv_bar_j[0]) - px_proj, float(uv_bar_j[1]) - py_proj], dtype=np.float64
    )

    j_proj = (1.0 / cz) * np.array(
        [
            [1.0, 0.0, -px_proj],
            [0.0, 1.0, -py_proj],
        ],
        dtype=np.float64,
    )
    p_bi = p_bc + z_i * (r_bc @ u_bar_i)
    pi_i = np.eye(3, dtype=np.float64) - np.outer(v_i, normal_w) / denom
    r_cj_t_vi = r_cj.T @ v_i
    b_n = s2_tangent_basis(normal_w)

    dp_dp_j = -r_cj.T
    dp_dphi_j = r_bc.T @ skew(r_j.T @ (p_w - p_j))
    dp_dp_i = r_cj.T @ pi_i
    dp_dphi_i = -r_cj.T @ pi_i @ r_i @ skew(p_bi)
    dp_dd = (r_cj_t_vi / denom).reshape(3, 1)
    dp_dxi_pi = -np.outer(r_cj_t_vi, p_w @ b_n) / denom

    return VisualFactorEvaluation(
        residual=residual,
        j_p_j=-j_proj @ dp_dp_j,
        j_phi_j=-j_proj @ dp_dphi_j,
        j_p_i=-j_proj @ dp_dp_i,
        j_phi_i=-j_proj @ dp_dphi_i,
        j_d=-j_proj @ dp_dd,
        j_xi_pi=-j_proj @ dp_dxi_pi,
        valid=True,
    )


def _hartley_normalize(pts: Float64Array) -> tuple[Float64Array, Float64Array]:
    mean = np.mean(pts, axis=0)
    shifted = pts - mean
    mean_dist = float(np.mean(np.linalg.norm(shifted, axis=1)))
    if not math.isfinite(mean_dist) or mean_dist <= 1e-12:
        return pts.copy(), np.eye(3, dtype=np.float64)
    scale = math.sqrt(2.0) / mean_dist
    t_mat = np.array(
        [
            [scale, 0.0, -scale * float(mean[0])],
            [0.0, scale, -scale * float(mean[1])],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return shifted * scale, t_mat


def estimate_homography_dlt(u_bar_i: Float64Array, u_bar_j: Float64Array) -> Float64Array | None:
    """Estimate 3x3 homography H (u_j ~ H u_i) using Hartley-normalized DLT (4+ points)."""
    pts_i = np.asarray(u_bar_i, dtype=np.float64)
    pts_j = np.asarray(u_bar_j, dtype=np.float64)
    if pts_i.ndim != 2 or pts_i.shape[1] != 2 or pts_j.shape != pts_i.shape:
        raise ValueError("u_bar_i and u_bar_j must have matching shape (N, 2)")
    n_pts = pts_i.shape[0]
    if n_pts < 4:
        return None
    if not (np.all(np.isfinite(pts_i)) and np.all(np.isfinite(pts_j))):
        return None

    ni, t_i = _hartley_normalize(pts_i)
    nj, t_j = _hartley_normalize(pts_j)

    a_mat = np.zeros((2 * n_pts, 9), dtype=np.float64)
    xi = ni[:, 0]
    yi = ni[:, 1]
    xj = nj[:, 0]
    yj = nj[:, 1]

    a_mat[0::2, 0] = -xi
    a_mat[0::2, 1] = -yi
    a_mat[0::2, 2] = -1.0
    a_mat[0::2, 6] = xj * xi
    a_mat[0::2, 7] = xj * yi
    a_mat[0::2, 8] = xj

    a_mat[1::2, 3] = -xi
    a_mat[1::2, 4] = -yi
    a_mat[1::2, 5] = -1.0
    a_mat[1::2, 6] = yj * xi
    a_mat[1::2, 7] = yj * yi
    a_mat[1::2, 8] = yj

    _, _, vt = np.linalg.svd(a_mat)
    h_norm = vt[-1, :].reshape(3, 3)
    h_mat = np.linalg.solve(t_j, h_norm @ t_i)
    if not np.all(np.isfinite(h_mat)):
        return None
    h_scale = float(h_mat[2, 2])
    if abs(h_scale) > 1e-12:
        h_mat /= h_scale
    else:
        frob = float(np.linalg.norm(h_mat))
        if frob <= 1e-12:
            return None
        h_mat /= frob
    return h_mat


def _symmetric_transfer_error_px(
    h_mat: Float64Array,
    u_bar_i: Float64Array,
    u_bar_j: Float64Array,
    fx_px: float,
    fy_px: float,
) -> Float64Array:
    n_pts = u_bar_i.shape[0]
    err = np.full(n_pts, np.inf, dtype=np.float64)
    try:
        h_inv = np.linalg.inv(h_mat)
    except np.linalg.LinAlgError:
        return err

    ones = np.ones((n_pts, 1), dtype=np.float64)
    ui_h = np.hstack((u_bar_i, ones))
    uj_h = np.hstack((u_bar_j, ones))
    proj_j = (h_mat @ ui_h.T).T
    proj_i = (h_inv @ uj_h.T).T
    good = (np.abs(proj_j[:, 2]) > 1e-9) & (np.abs(proj_i[:, 2]) > 1e-9)
    if not np.any(good):
        return err

    diff_j = u_bar_j[good] - proj_j[good, 0:2] / proj_j[good, 2:3]
    diff_i = u_bar_i[good] - proj_i[good, 0:2] / proj_i[good, 2:3]
    ej_px = np.hypot(diff_j[:, 0] * fx_px, diff_j[:, 1] * fy_px)
    ei_px = np.hypot(diff_i[:, 0] * fx_px, diff_i[:, 1] * fy_px)
    err[good] = np.sqrt(0.5 * (ej_px * ej_px + ei_px * ei_px))
    return err


def estimate_homography_ransac(
    u_bar_i: Float64Array,
    u_bar_j: Float64Array,
    fx_px: float,
    fy_px: float,
    cfg: InitializationConfig,
    seed: int = 0,
) -> HomographyRansacResult:
    """Deterministic 4-pt Hartley DLT RANSAC with symmetric transfer error in px (Spec §5.1)."""
    pts_i = np.asarray(u_bar_i, dtype=np.float64)
    pts_j = np.asarray(u_bar_j, dtype=np.float64)
    if pts_i.ndim != 2 or pts_i.shape[1] != 2 or pts_j.shape != pts_i.shape:
        raise ValueError("u_bar_i and u_bar_j must have matching shape (N, 2)")
    n_pts = pts_i.shape[0]
    if n_pts < 4:
        return HomographyRansacResult(
            homography=np.eye(3, dtype=np.float64),
            inlier_mask=np.zeros(n_pts, dtype=bool),
            num_inliers=0,
            inlier_ratio=0.0,
            valid=False,
        )

    rng = np.random.default_rng(seed)
    thresh_px = cfg.ransac_reproj_thresh_px
    best_inliers = np.zeros(n_pts, dtype=bool)
    best_count = 0
    best_err_sum = np.inf
    best_h = np.eye(3, dtype=np.float64)

    for _ in range(cfg.ransac_max_iters):
        sample_idx = rng.choice(n_pts, size=4, replace=False)
        h_cand = estimate_homography_dlt(pts_i[sample_idx], pts_j[sample_idx])
        if h_cand is None:
            continue
        errs = _symmetric_transfer_error_px(h_cand, pts_i, pts_j, fx_px, fy_px)
        inliers = errs <= thresh_px
        count = int(np.sum(inliers))
        err_sum = float(np.sum(errs[inliers])) if count > 0 else np.inf
        if count > best_count or (count == best_count and err_sum < best_err_sum):
            best_count = count
            best_inliers = inliers
            best_err_sum = err_sum
            best_h = h_cand

    if best_count >= 4:
        h_refit = estimate_homography_dlt(pts_i[best_inliers], pts_j[best_inliers])
        if h_refit is not None:
            errs = _symmetric_transfer_error_px(h_refit, pts_i, pts_j, fx_px, fy_px)
            inliers_refit = errs <= thresh_px
            count_refit = int(np.sum(inliers_refit))
            if count_refit >= best_count:
                best_h = h_refit
                best_inliers = inliers_refit
                best_count = count_refit

    ratio = float(best_count) / float(n_pts)
    valid = best_count >= 4
    return HomographyRansacResult(
        homography=best_h,
        inlier_mask=best_inliers,
        num_inliers=best_count,
        inlier_ratio=ratio,
        valid=valid,
    )


def decompose_homography_malis_vargas(
    homography: Float64Array,
    u_bar_i_inliers: Float64Array,
    d_r_cj_ci_imu: Float64Array,
    cfg: InitializationConfig,
) -> HomographyDecompositionResult:
    """Exact Malis-Vargas SVD decomposition selecting n_Ci^T e3 > 0 and min IMU angle error."""
    eye3 = np.eye(3, dtype=np.float64)
    zero3 = np.zeros(3, dtype=np.float64)
    h_mat = np.asarray(homography, dtype=np.float64).copy()
    pts_i = np.asarray(u_bar_i_inliers, dtype=np.float64)
    r_imu = np.asarray(d_r_cj_ci_imu, dtype=np.float64)
    if h_mat.shape != (3, 3) or not np.all(np.isfinite(h_mat)):
        raise ValueError("homography must be a finite (3, 3) matrix")
    if r_imu.shape != (3, 3) or not np.all(np.isfinite(r_imu)):
        raise ValueError("d_r_cj_ci_imu must be a finite (3, 3) matrix")
    if pts_i.ndim != 2 or pts_i.shape[1] != 2 or pts_i.shape[0] == 0:
        raise ValueError("u_bar_i_inliers must be a non-empty (N, 2) array")

    det_h = float(np.linalg.det(h_mat))
    if not math.isfinite(det_h) or abs(det_h) <= 1e-12:
        return HomographyDecompositionResult(eye3, zero3, zero3, math.inf, 0.0, False)
    if det_h < 0.0:
        h_mat = -h_mat

    u_mat, sing, vt = np.linalg.svd(h_mat)
    if float(sing[1]) <= 1e-12:
        return HomographyDecompositionResult(eye3, zero3, zero3, math.inf, 0.0, False)

    d1 = float(sing[0] / sing[1])
    d3 = float(sing[2] / sing[1])
    sigma_sep = d1 - d3
    if sigma_sep <= cfg.svd_sep_eps:
        return HomographyDecompositionResult(eye3, zero3, zero3, math.inf, sigma_sep, False)

    v_mat = vt.T.copy()
    if float(np.linalg.det(u_mat)) < 0.0:
        u_mat[:, 2] *= -1.0
        v_mat[:, 2] *= -1.0
    if float(np.linalg.det(v_mat)) < 0.0:
        v_mat[:, 2] *= -1.0

    denom = d1 * d1 - d3 * d3
    x1 = math.sqrt(max(d1 * d1 - 1.0, 0.0) / denom)
    x3 = math.sqrt(max(1.0 - d3 * d3, 0.0) / denom)
    cos_t = (1.0 + d1 * d3) / (d1 + d3)

    ones = np.ones((pts_i.shape[0], 1), dtype=np.float64)
    u_hom = np.hstack((pts_i, ones))

    best_err = math.inf
    best_r = eye3
    best_n = zero3
    best_t = zero3
    found = False

    for e1 in (1.0, -1.0):
        for e3 in (1.0, -1.0):
            sin_t = (d1 - d3) * e1 * e3 * x1 * x3
            r_prime = np.array(
                [
                    [cos_t, 0.0, -sin_t],
                    [0.0, 1.0, 0.0],
                    [sin_t, 0.0, cos_t],
                ],
                dtype=np.float64,
            )
            n_prime = np.array([e1 * x1, 0.0, e3 * x3], dtype=np.float64)
            t_prime = (d1 - d3) * np.array([e1 * x1, 0.0, -e3 * x3], dtype=np.float64)

            r_cand = u_mat @ r_prime @ v_mat.T
            n_cand = v_mat @ n_prime
            t_cand = u_mat @ t_prime
            n_cand /= float(np.linalg.norm(n_cand))

            # ADR-002 §1: room-to-wall normal points into forward half-space (n_Ci^T e3 > 0).
            if float(n_cand[2]) <= 0.0:
                continue

            # Positive depth in both frame i (n_Ci^T u_i > 0) and frame j (Z_j > 0).
            inv_z_i = u_hom @ n_cand
            if not np.all(inv_z_i > 1e-6):
                continue
            z_i = 1.0 / inv_z_i
            p_cj = (r_cand @ u_hom.T) * z_i[None, :] + t_cand[:, None]
            if not np.all(p_cj[2, :] > 1e-6):
                continue

            rot_err = float(np.linalg.norm(log_so3(r_cand.T @ r_imu)))
            if rot_err < best_err:
                best_err = rot_err
                best_r = r_cand
                best_n = n_cand
                best_t = t_cand
                found = True

    return HomographyDecompositionResult(
        r_cj_ci=best_r,
        n_ci=best_n,
        t_over_d=best_t,
        rot_error_rad=best_err,
        sigma_sep=sigma_sep,
        valid=found,
    )
