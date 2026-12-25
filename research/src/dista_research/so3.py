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
