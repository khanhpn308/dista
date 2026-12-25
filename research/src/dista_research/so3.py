"""SO(3) and S^2 manifold utilities in float64 (Proposal §1.1, §1.4, ADR-002 §4)."""

from __future__ import annotations

import math

import numpy as np
from numpy.typing import NDArray

Float64Array = NDArray[np.float64]

SMALL_ANGLE_RAD: float = 1e-7
NEAR_PI_MARGIN_RAD: float = 1e-5


def skew(v: Float64Array) -> Float64Array:
    """Return the 3x3 skew-symmetric matrix (v)_x such that (v)_x @ u = v x u."""
    arr = np.asarray(v, dtype=np.float64)
    if arr.shape != (3,) or not np.all(np.isfinite(arr)):
        raise ValueError("v must be a finite (3,) vector")
    vx, vy, vz = float(arr[0]), float(arr[1]), float(arr[2])
    return np.array(
        [
            [0.0, -vz, vy],
            [vz, 0.0, -vx],
            [-vy, vx, 0.0],
        ],
        dtype=np.float64,
    )


def vee(mat: Float64Array) -> Float64Array:
    """Inverse of skew(): extract vector from the skew-symmetric part of a 3x3 matrix."""
    arr = np.asarray(mat, dtype=np.float64)
    if arr.shape != (3, 3) or not np.all(np.isfinite(arr)):
        raise ValueError("mat must be a finite (3, 3) matrix")
    return 0.5 * np.array(
        [
            arr[2, 1] - arr[1, 2],
            arr[0, 2] - arr[2, 0],
            arr[1, 0] - arr[0, 1],
        ],
        dtype=np.float64,
    )


def exp_so3(phi: Float64Array) -> Float64Array:
    """Exponential map so(3) -> SO(3) with Taylor fallback for theta < 1e-7 rad."""
    vec = np.asarray(phi, dtype=np.float64)
    if vec.shape != (3,) or not np.all(np.isfinite(vec)):
        raise ValueError("phi must be a finite (3,) vector")
    k_mat = skew(vec)
    theta = float(np.linalg.norm(vec))
    eye = np.eye(3, dtype=np.float64)
    if theta < SMALL_ANGLE_RAD:
        a = 1.0 - (theta * theta) / 6.0
        b = 0.5 - (theta * theta) / 24.0
    else:
        a = math.sin(theta) / theta
        b = (1.0 - math.cos(theta)) / (theta * theta)
    return eye + a * k_mat + b * (k_mat @ k_mat)


def log_so3(rot: Float64Array) -> Float64Array:
    """Logarithm map SO(3) -> so(3) with small-angle and near-pi branches."""
    r_mat = np.asarray(rot, dtype=np.float64)
    if r_mat.shape != (3, 3) or not np.all(np.isfinite(r_mat)):
        raise ValueError("rot must be a finite (3, 3) matrix")
    cos_theta = float(np.clip(0.5 * (np.trace(r_mat) - 1.0), -1.0, 1.0))
    skew_vec = vee(r_mat)
    # atan2 preserves full float64 precision near both 0 and pi (unlike acos).
    theta = math.atan2(float(np.linalg.norm(skew_vec)), cos_theta)

    if theta < SMALL_ANGLE_RAD:
        return skew_vec

    if theta > math.pi - NEAR_PI_MARGIN_RAD:
        # Near pi: R + I = 2 * u * u^T (up to small O(pi-theta) skew term).
        r_sym = 0.5 * (r_mat + r_mat.T)
        diag = 0.5 * (np.diag(r_sym) + 1.0)
        idx = int(np.argmax(diag))
        axis = np.zeros(3, dtype=np.float64)
        axis_i = math.sqrt(max(float(diag[idx]), 0.0))
        if axis_i < 1e-12:
            return np.array([theta, 0.0, 0.0], dtype=np.float64)
        axis[idx] = axis_i
        for j in range(3):
            if j != idx:
                axis[j] = 0.5 * float(r_sym[idx, j]) / axis_i
        axis_norm = float(np.linalg.norm(axis))
        if axis_norm > 0.0:
            axis /= axis_norm
        # Disambiguate global sign using the skew-symmetric part when theta < pi.
        if float(np.dot(skew_vec, axis)) < 0.0:
            axis = -axis
        return theta * axis

    factor = theta / (2.0 * math.sin(theta))
    return factor * np.array(
        [
            r_mat[2, 1] - r_mat[1, 2],
            r_mat[0, 2] - r_mat[2, 0],
            r_mat[1, 0] - r_mat[0, 1],
        ],
        dtype=np.float64,
    )


def right_jacobian_so3(phi: Float64Array) -> Float64Array:
    """Right Jacobian J_r(phi) of SO(3) with Taylor fallback for theta < 1e-7 rad (Spec §4.2)."""
    vec = np.asarray(phi, dtype=np.float64)
    if vec.shape != (3,) or not np.all(np.isfinite(vec)):
        raise ValueError("phi must be a finite (3,) vector")
    k_mat = skew(vec)
    theta = float(np.linalg.norm(vec))
    eye = np.eye(3, dtype=np.float64)
    if theta < SMALL_ANGLE_RAD:
        return eye - 0.5 * k_mat + (1.0 / 6.0) * (k_mat @ k_mat)
    t2 = theta * theta
    c1 = (1.0 - math.cos(theta)) / t2
    c2 = (theta - math.sin(theta)) / (t2 * theta)
    return eye - c1 * k_mat + c2 * (k_mat @ k_mat)


def right_jacobian_inv_so3(phi: Float64Array) -> Float64Array:
    """Inverse right Jacobian J_r^{-1}(phi) of SO(3) with Taylor fallback (Spec §4.2)."""
    vec = np.asarray(phi, dtype=np.float64)
    if vec.shape != (3,) or not np.all(np.isfinite(vec)):
        raise ValueError("phi must be a finite (3,) vector")
    k_mat = skew(vec)
    theta = float(np.linalg.norm(vec))
    eye = np.eye(3, dtype=np.float64)
    if theta < SMALL_ANGLE_RAD:
        return eye + 0.5 * k_mat + (1.0 / 12.0) * (k_mat @ k_mat)
    t2 = theta * theta
    sin_t = math.sin(theta)
    if abs(sin_t) < 1e-12:
        raise ValueError("right_jacobian_inv_so3 is singular at theta = pi")
    c2 = (1.0 / t2) - (1.0 + math.cos(theta)) / (2.0 * theta * sin_t)
    return eye + 0.5 * k_mat + c2 * (k_mat @ k_mat)


def s2_tangent_basis(normal: Float64Array) -> Float64Array:
    """Deterministic orthonormal tangent basis B_n = [b1, b2] in R^{3x2} perpendicular to n."""
    n_vec = np.asarray(normal, dtype=np.float64)
    if n_vec.shape != (3,) or not np.all(np.isfinite(n_vec)):
        raise ValueError("normal must be a finite (3,) vector")
    norm = float(np.linalg.norm(n_vec))
    if norm <= 1e-12:
        raise ValueError("normal must be nonzero")
    n_unit = n_vec / norm
    anchor = (
        np.array([1.0, 0.0, 0.0], dtype=np.float64)
        if abs(float(n_unit[0])) < 0.9
        else np.array([0.0, 1.0, 0.0], dtype=np.float64)
    )
    b1 = anchor - float(np.dot(anchor, n_unit)) * n_unit
    b1 /= float(np.linalg.norm(b1))
    b2 = np.cross(n_unit, b1)
    b2 /= float(np.linalg.norm(b2))
    return np.column_stack((b1, b2))


def exp_s2(normal: Float64Array, omega: Float64Array) -> Float64Array:
    """Exponential retraction on S^2: Exp_{S^2}(n, omega) with Taylor fallback and renorm."""
    n_vec = np.asarray(normal, dtype=np.float64)
    w_vec = np.asarray(omega, dtype=np.float64)
    if n_vec.shape != (3,) or w_vec.shape != (3,):
        raise ValueError("normal and omega must be (3,) vectors")
    if not (np.all(np.isfinite(n_vec)) and np.all(np.isfinite(w_vec))):
        raise ValueError("normal and omega must be finite")
    n_norm = float(np.linalg.norm(n_vec))
    if n_norm <= 1e-12:
        raise ValueError("normal must be nonzero")
    n_unit = n_vec / n_norm
    theta = float(np.linalg.norm(w_vec))
    if theta < SMALL_ANGLE_RAD:
        sinc = 1.0 - (theta * theta) / 6.0
        cos_t = 1.0 - 0.5 * theta * theta
    else:
        sinc = math.sin(theta) / theta
        cos_t = math.cos(theta)
    out = cos_t * n_unit + sinc * w_vec
    out /= float(np.linalg.norm(out))
    return out


def log_s2(n_bar: Float64Array, n_hat: Float64Array) -> Float64Array:
    """Logarithm map on S^2: tangent vector at n_bar pointing toward n_hat."""
    a = np.asarray(n_bar, dtype=np.float64)
    b = np.asarray(n_hat, dtype=np.float64)
    if a.shape != (3,) or b.shape != (3,):
        raise ValueError("n_bar and n_hat must be (3,) vectors")
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))):
        raise ValueError("n_bar and n_hat must be finite")
    a_norm = float(np.linalg.norm(a))
    b_norm = float(np.linalg.norm(b))
    if a_norm <= 1e-12 or b_norm <= 1e-12:
        raise ValueError("n_bar and n_hat must be nonzero")
    n1 = a / a_norm
    n2 = b / b_norm
    c = float(np.clip(np.dot(n1, n2), -1.0, 1.0))
    w = n2 - c * n1
    w_norm = float(np.linalg.norm(w))
    theta = math.atan2(w_norm, c)
    if theta < SMALL_ANGLE_RAD:
        return w
    if w_norm < 1e-12:
        return math.pi * s2_tangent_basis(n1)[:, 0]
    return (theta / w_norm) * w


def parallel_transport_rotation(n_old: Float64Array, n_new: Float64Array) -> Float64Array:
    """Minimal-rotation SO(3) matrix mapping unit normal n_old to n_new."""
    a = np.asarray(n_old, dtype=np.float64)
    b = np.asarray(n_new, dtype=np.float64)
    if a.shape != (3,) or b.shape != (3,):
        raise ValueError("n_old and n_new must be (3,) vectors")
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))):
        raise ValueError("n_old and n_new must be finite")
    a_norm = float(np.linalg.norm(a))
    b_norm = float(np.linalg.norm(b))
    if a_norm <= 1e-12 or b_norm <= 1e-12:
        raise ValueError("n_old and n_new must be nonzero")
    n1 = a / a_norm
    n2 = b / b_norm
    c = float(np.clip(np.dot(n1, n2), -1.0, 1.0))
    v = np.asarray(np.cross(n1, n2), dtype=np.float64)
    if 1.0 + c > 1e-12:
        vx = skew(v)
        return np.eye(3, dtype=np.float64) + vx + (vx @ vx) / (1.0 + c)
    u = s2_tangent_basis(n1)[:, 0]
    return -np.eye(3, dtype=np.float64) + 2.0 * np.outer(u, u)


def parallel_transport_basis(
    n_old: Float64Array,
    n_new: Float64Array,
    b_old: Float64Array,
) -> Float64Array:
    """Parallel-transport tangent basis b_old from n_old to n_new with Gram-Schmidt renorm."""
    a = np.asarray(n_old, dtype=np.float64)
    b = np.asarray(n_new, dtype=np.float64)
    basis = np.asarray(b_old, dtype=np.float64)
    if a.shape != (3,) or b.shape != (3,) or basis.shape != (3, 2):
        raise ValueError("n_old and n_new must be (3,) and b_old must be (3, 2)")
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b)) and np.all(np.isfinite(basis))):
        raise ValueError("n_old, n_new, and b_old must be finite")
    a_norm = float(np.linalg.norm(a))
    b_norm = float(np.linalg.norm(b))
    if a_norm <= 1e-12 or b_norm <= 1e-12:
        raise ValueError("n_old and n_new must be nonzero")
    n2 = b / b_norm
    r_pt = parallel_transport_rotation(a / a_norm, n2)
    b_rot = r_pt @ basis
    b1 = b_rot[:, 0] - float(np.dot(b_rot[:, 0], n2)) * n2
    b1_norm = float(np.linalg.norm(b1))
    if b1_norm <= 1e-12:
        raise ValueError("parallel-transported basis vector b1 degenerated")
    b1 /= b1_norm
    b2 = np.cross(n2, b1)
    b2_norm = float(np.linalg.norm(b2))
    if b2_norm <= 1e-12:
        raise ValueError("parallel-transported basis vector b2 degenerated")
    b2 /= b2_norm
    return np.column_stack((b1, b2))


def plane_boxplus(
    normal_w: Float64Array,
    b_n: Float64Array,
    d_m: float,
    dxi_pi: Float64Array,
    dd: float,
) -> tuple[Float64Array, Float64Array, float]:
    """Plane manifold retraction (n, B_n, d) [+] (dxi_pi, dd)."""
    n_vec = np.asarray(normal_w, dtype=np.float64)
    basis = np.asarray(b_n, dtype=np.float64)
    dxi = np.asarray(dxi_pi, dtype=np.float64)
    if n_vec.shape != (3,) or basis.shape != (3, 2) or dxi.shape != (2,):
        raise ValueError("normal_w must be (3,), b_n must be (3, 2), dxi_pi must be (2,)")
    if not (
        np.all(np.isfinite(n_vec))
        and np.all(np.isfinite(basis))
        and np.all(np.isfinite(dxi))
        and math.isfinite(float(d_m))
        and math.isfinite(float(dd))
    ):
        raise ValueError("all plane_boxplus inputs must be finite")
    n_new = exp_s2(n_vec, basis @ dxi)
    b_new = parallel_transport_basis(n_vec, n_new, basis)
    d_new = float(d_m + dd)
    return n_new, b_new, d_new


def plane_boxminus(
    n_bar: Float64Array,
    b_bar: Float64Array,
    d_bar: float,
    n_hat: Float64Array,
    d_hat: float,
) -> tuple[Float64Array, float]:
    """Plane manifold difference (n_hat, d_hat) [-] (n_bar, B_bar, d_bar)."""
    nb = np.asarray(n_bar, dtype=np.float64)
    basis = np.asarray(b_bar, dtype=np.float64)
    nh = np.asarray(n_hat, dtype=np.float64)
    if nb.shape != (3,) or basis.shape != (3, 2) or nh.shape != (3,):
        raise ValueError("n_bar and n_hat must be (3,), b_bar must be (3, 2)")
    if not (
        np.all(np.isfinite(nb))
        and np.all(np.isfinite(basis))
        and np.all(np.isfinite(nh))
        and math.isfinite(float(d_bar))
        and math.isfinite(float(d_hat))
    ):
        raise ValueError("all plane_boxminus inputs must be finite")
    dxi_pi = basis.T @ log_s2(nb, nh)
    dd = float(d_hat - d_bar)
    return dxi_pi, dd


def wall_distance_and_jacobian(
    r_wb: Float64Array,
    p_w: Float64Array,
    p_bc: Float64Array,
    normal_w: Float64Array,
    b_n: Float64Array,
    d_m: float,
) -> tuple[float, Float64Array]:
    """Perpendicular distance d_perp and Jacobian wrt (dphi_k, dp_k, dxi_pi, dd) (Spec §2)."""
    rot = np.asarray(r_wb, dtype=np.float64)
    pos = np.asarray(p_w, dtype=np.float64)
    ext = np.asarray(p_bc, dtype=np.float64)
    n_vec = np.asarray(normal_w, dtype=np.float64)
    basis = np.asarray(b_n, dtype=np.float64)
    if (
        rot.shape != (3, 3)
        or pos.shape != (3,)
        or ext.shape != (3,)
        or n_vec.shape != (3,)
        or basis.shape != (3, 2)
    ):
        raise ValueError("invalid shape in wall_distance_and_jacobian")
    if not (
        np.all(np.isfinite(rot))
        and np.all(np.isfinite(pos))
        and np.all(np.isfinite(ext))
        and np.all(np.isfinite(n_vec))
        and np.all(np.isfinite(basis))
        and math.isfinite(float(d_m))
    ):
        raise ValueError("all wall_distance_and_jacobian inputs must be finite")
    p_c = pos + rot @ ext
    d_perp = float(d_m - np.dot(n_vec, p_c))
    j_phi = n_vec @ (rot @ skew(ext))
    j_p = -n_vec
    j_xi = -(p_c @ basis)
    j_d = np.array([1.0], dtype=np.float64)
    j = np.concatenate((j_phi, j_p, j_xi, j_d)).reshape(1, 9)
    return d_perp, j


def gauge_invariant_distance_sigma(
    j_d_perp: Float64Array,
    p_sub_9x9: Float64Array,
) -> float:
    """Propagated 1-sigma uncertainty of d_perp from the 9x9 (R_k, p_k, pi) covariance block."""
    j_arr = np.asarray(j_d_perp, dtype=np.float64)
    p_arr = np.asarray(p_sub_9x9, dtype=np.float64)
    if j_arr.shape not in ((1, 9), (9,)) or p_arr.shape != (9, 9):
        raise ValueError("j_d_perp must be (1, 9) or (9,) and p_sub_9x9 must be (9, 9)")
    if not (np.all(np.isfinite(j_arr)) and np.all(np.isfinite(p_arr))):
        raise ValueError("j_d_perp and p_sub_9x9 must be finite")
    j = j_arr.reshape(1, 9)
    var = float((j @ p_arr @ j.T)[0, 0])
    if not math.isfinite(var):
        raise ValueError("computed wall distance variance is not finite")
    return math.sqrt(max(var, 0.0))


def rot_x(angle_rad: float) -> Float64Array:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, c, -s],
            [0.0, s, c],
        ],
        dtype=np.float64,
    )


def rot_y(angle_rad: float) -> Float64Array:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return np.array(
        [
            [c, 0.0, s],
            [0.0, 1.0, 0.0],
            [-s, 0.0, c],
        ],
        dtype=np.float64,
    )


def rot_z(angle_rad: float) -> Float64Array:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return np.array(
        [
            [c, -s, 0.0],
            [s, c, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def nominal_r_bc(sensor_orientation_deg: int) -> Float64Array:
    """Nominal back-camera-to-IMU rotation R_BC = diag(1, -1, -1) @ R_z(+theta_s) (ADR-002 §4)."""
    if sensor_orientation_deg not in (0, 90, 180, 270):
        raise ValueError("sensor_orientation_deg must be one of {0, 90, 180, 270}")
    flip = np.diag(np.array([1.0, -1.0, -1.0], dtype=np.float64))
    return flip @ rot_z(math.radians(float(sensor_orientation_deg)))


def gravity_aligned_rotation(a_mean: Float64Array) -> Float64Array:
    """Compute yaw-zero R_0 such that R_0 @ (a_mean / ||a_mean||) = [0, 0, 1]^T (Spec §5.1)."""
    acc = np.asarray(a_mean, dtype=np.float64)
    if acc.shape != (3,) or not np.all(np.isfinite(acc)):
        raise ValueError("a_mean must be a finite (3,) vector")
    norm = float(np.linalg.norm(acc))
    if norm <= 1e-12:
        raise ValueError("a_mean must be nonzero")
    u_x, u_y, u_z = (acc / norm).tolist()
    roll = math.atan2(u_y, u_z)
    pitch = math.atan2(-u_x, math.hypot(u_y, u_z))
    return rot_y(pitch) @ rot_x(roll)
