"""On-Manifold SO(3) IMU preintegration, async stream merging, and Proposal §1.7 factor."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

import numpy as np
from numpy.typing import NDArray

from dista_research.so3 import exp_so3, log_so3, right_jacobian_inv_so3, right_jacobian_so3, skew
from dista_research.vio_config import ImuNoiseConfig, PoseState

Float64Array = NDArray[np.float64]

ImuSensorType = Literal["acc", "gyro"]


@dataclass(frozen=True)
class RawImuSample:
    """Single asynchronous Android SensorManager event on CLOCK_BOOTTIME."""

    t_ns: int
    sensor_type: ImuSensorType
    xyz: Float64Array

    def __post_init__(self) -> None:
        if self.xyz.shape != (3,):
            raise ValueError("xyz must be a (3,) vector")


@dataclass(frozen=True)
class MergedImuSample:
    """Time-aligned (t_s, gyro, acc) point after async merge and boundary clipping."""

    t_s: float
    gyro_rad_s: Float64Array
    acc_m_s2: Float64Array


@dataclass(frozen=True)
class ImuPreintegrationResult:
    """Preintegrated factor delta measurements, 15x15 covariance, and 5 bias Jacobians."""

    delta_r: Float64Array
    delta_v_m_s: Float64Array
    delta_p_m: Float64Array
    dt_ij_s: float
    covariance_15x15: Float64Array
    covariance_9x9: Float64Array
    bg_bar_rad_s: Float64Array
    ba_bar_m_s2: Float64Array
    j_r_bg: Float64Array
    j_v_bg: Float64Array
    j_v_ba: Float64Array
    j_p_bg: Float64Array
    j_p_ba: Float64Array
    imu_valid: bool
    num_steps: int


@dataclass(frozen=True)
class ImuFactorEvaluation:
    """15-dim IMU residual [r_dR, r_dv, r_dp, r_bg, r_ba] and all 10 analytic Jacobian blocks."""

    residual: Float64Array
    j_phi_i: Float64Array
    j_p_i: Float64Array
    j_v_i: Float64Array
    j_bg_i: Float64Array
    j_ba_i: Float64Array
    j_phi_j: Float64Array
    j_p_j: Float64Array
    j_v_j: Float64Array
    j_bg_j: Float64Array
    j_ba_j: Float64Array


def _sanitize_stream(samples: Sequence[RawImuSample]) -> tuple[Float64Array, Float64Array]:
    """Filter non-finite samples, sort by timestamp, and deduplicate dt == 0 (keep last)."""
    finite_rows: list[tuple[int, Float64Array]] = []
    for s in samples:
        xyz = np.asarray(s.xyz, dtype=np.float64)
        if np.all(np.isfinite(xyz)):
            finite_rows.append((int(s.t_ns), xyz))
    if not finite_rows:
        return np.empty(0, dtype=np.float64), np.empty((0, 3), dtype=np.float64)
    finite_rows.sort(key=lambda item: item[0])
    # Deduplicate identical timestamps (SensorManager monotonic gate uses >=).
    dedup_t: list[int] = []
    dedup_v: list[Float64Array] = []
    for t_ns, xyz in finite_rows:
        if dedup_t and t_ns == dedup_t[-1]:
            dedup_v[-1] = xyz
        else:
            dedup_t.append(t_ns)
            dedup_v.append(xyz)
    return np.asarray(dedup_t, dtype=np.float64), np.vstack(dedup_v)


def _interp_clamped(t_query: float, times: Float64Array, values: Float64Array) -> Float64Array:
    """Linearly interpolate (N, 3) stream at t_query with edge clamping (Spec §4.1)."""
    if times.size == 1 or t_query <= float(times[0]):
        return np.asarray(values[0], dtype=np.float64).copy()
    if t_query >= float(times[-1]):
        return np.asarray(values[-1], dtype=np.float64).copy()
    hi = int(np.searchsorted(times, t_query, side="right"))
    lo = hi - 1
    t0 = float(times[lo])
    t1 = float(times[hi])
    denom = t1 - t0
    if denom <= 0.0:
        return np.asarray(values[hi], dtype=np.float64).copy()
    alpha = (t_query - t0) / denom
    interp: Float64Array = (1.0 - alpha) * values[lo] + alpha * values[hi]
    return interp


def merge_and_clip_imu_samples(
    gyro_samples: Sequence[RawImuSample],
    acc_samples: Sequence[RawImuSample],
    t_i_ns: int,
    t_j_ns: int,
    max_gap_s: float = 0.050,
) -> tuple[list[MergedImuSample], bool]:
    """Merge async gyro/acc streams and clip exactly to [t_i_ns, t_j_ns] (Spec §4.1).

    Takes gyro timestamps strictly inside (t_i_ns, t_j_ns) plus exact boundary endpoints
    t_i_ns and t_j_ns, linearly interpolating accel at every timestamp (edge-clamped)
    and gyro at both boundaries. Returns (merged_samples, imu_valid).
    """
    if t_j_ns <= t_i_ns or max_gap_s <= 0.0 or not math.isfinite(max_gap_s):
        return [], False
    gyro_t, gyro_v = _sanitize_stream(gyro_samples)
    acc_t, acc_v = _sanitize_stream(acc_samples)
    if gyro_t.size == 0 or acc_t.size == 0:
        return [], False

    t_i_f = float(t_i_ns)
    t_j_f = float(t_j_ns)
    inside_mask = (gyro_t > t_i_f) & (gyro_t < t_j_f)
    merged_times = [t_i_f] + [float(t) for t in gyro_t[inside_mask]] + [t_j_f]

    merged: list[MergedImuSample] = []
    imu_valid = True
    prev_t_ns: float | None = None
    for t_ns_f in merged_times:
        if prev_t_ns is not None:
            dt_s = (t_ns_f - prev_t_ns) * 1e-9
            if dt_s <= 0.0:
                continue
            if dt_s > max_gap_s:
                imu_valid = False
        gyro_xyz = _interp_clamped(t_ns_f, gyro_t, gyro_v)
        acc_xyz = _interp_clamped(t_ns_f, acc_t, acc_v)
        if not (np.all(np.isfinite(gyro_xyz)) and np.all(np.isfinite(acc_xyz))):
            imu_valid = False
            continue
        merged.append(
            MergedImuSample(
                t_s=(t_ns_f - t_i_f) * 1e-9,
                gyro_rad_s=gyro_xyz,
                acc_m_s2=acc_xyz,
            )
        )
        prev_t_ns = t_ns_f

    if len(merged) < 2:
        imu_valid = False
    return merged, imu_valid


def needs_repropagation(
    bg: Float64Array,
    ba: Float64Array,
    bg_bar: Float64Array,
    ba_bar: Float64Array,
    cfg: ImuNoiseConfig,
) -> bool:
    """Return True if bias drift exceeds re-propagation thresholds (Spec §4.3)."""
    dbg = float(
        np.linalg.norm(np.asarray(bg, dtype=np.float64) - np.asarray(bg_bar, dtype=np.float64))
    )
    dba = float(
        np.linalg.norm(np.asarray(ba, dtype=np.float64) - np.asarray(ba_bar, dtype=np.float64))
    )
    return dbg > cfg.reprop_bg_thresh_rad_s or dba > cfg.reprop_ba_thresh_m_s2


class ImuPreintegrator:
    """On-manifold SO(3) IMU preintegrator storing samples for re-propagation (Spec §4.2)."""

    def __init__(self, cfg: ImuNoiseConfig | None = None) -> None:
        self.cfg = cfg if cfg is not None else ImuNoiseConfig()
        self._last_samples: list[MergedImuSample] = []
        self._last_imu_valid: bool = False

    def integrate(
        self,
        samples: Sequence[MergedImuSample],
        bg_bar: Float64Array,
        ba_bar: Float64Array,
        cfg: ImuNoiseConfig | None = None,
        imu_valid_in: bool = True,
    ) -> ImuPreintegrationResult:
        """Integrate merged IMU samples with exact Spec §4.2 update order."""
        noise_cfg = cfg if cfg is not None else self.cfg
        self.cfg = noise_cfg
        bg_0 = np.asarray(bg_bar, dtype=np.float64).copy()
        ba_0 = np.asarray(ba_bar, dtype=np.float64).copy()
        if bg_0.shape != (3,) or ba_0.shape != (3,):
            raise ValueError("bg_bar and ba_bar must be (3,) vectors")
        if not (np.all(np.isfinite(bg_0)) and np.all(np.isfinite(ba_0))):
            raise ValueError("bg_bar and ba_bar must be finite")

        self._last_samples = list(samples)
        self._last_imu_valid = imu_valid_in

        eye3 = np.eye(3, dtype=np.float64)
        zero3 = np.zeros((3, 3), dtype=np.float64)
        d_r = eye3.copy()
        d_v = np.zeros(3, dtype=np.float64)
        d_p = np.zeros(3, dtype=np.float64)
        sigma_9 = np.zeros((9, 9), dtype=np.float64)

        j_r_bg = zero3.copy()
        j_v_bg = zero3.copy()
        j_v_ba = zero3.copy()
        j_p_bg = zero3.copy()
        j_p_ba = zero3.copy()

        imu_valid = imu_valid_in and len(samples) >= 2
        dt_ij = 0.0
        num_steps = 0
        sigma_g2 = noise_cfg.sigma_g_rad_s_sqrt_hz**2
        sigma_a2 = noise_cfg.sigma_a_m_s2_sqrt_hz**2

        for m in range(len(samples) - 1):
            s0 = samples[m]
            s1 = samples[m + 1]
            dt = float(s1.t_s - s0.t_s)
            if not math.isfinite(dt) or dt <= 0.0:
                continue
            if not (np.all(np.isfinite(s0.gyro_rad_s)) and np.all(np.isfinite(s0.acc_m_s2))):
                imu_valid = False
                continue
            if dt > noise_cfg.imu_max_gap_s:
                imu_valid = False

            omega_hat = np.asarray(s0.gyro_rad_s, dtype=np.float64) - bg_0
            acc_hat = np.asarray(s0.acc_m_s2, dtype=np.float64) - ba_0
            phi_m = omega_hat * dt
            d_r_m = exp_so3(phi_m)
            j_r_m = right_jacobian_so3(phi_m)
            acc_skew = skew(acc_hat)
            d_r_acc_skew = d_r @ acc_skew
            dt2 = dt * dt

            # 1. Propagate 9x9 covariance [dphi, dv, dp] using pre-step d_r.
            a_mat = np.eye(9, dtype=np.float64)
            a_mat[0:3, 0:3] = d_r_m.T
            a_mat[3:6, 0:3] = -d_r_acc_skew * dt
            a_mat[6:9, 0:3] = -0.5 * d_r_acc_skew * dt2
            a_mat[6:9, 3:6] = eye3 * dt

            b_mat = np.zeros((9, 6), dtype=np.float64)
            b_mat[0:3, 0:3] = -j_r_m * dt
            b_mat[3:6, 3:6] = -d_r * dt
            b_mat[6:9, 3:6] = -0.5 * d_r * dt2

            q_d = np.zeros((6, 6), dtype=np.float64)
            q_d[0:3, 0:3] = (sigma_g2 / dt) * eye3
            q_d[3:6, 3:6] = (sigma_a2 / dt) * eye3

            sigma_9 = a_mat @ sigma_9 @ a_mat.T + b_mat @ q_d @ b_mat.T

            # 2. Update 5 bias Jacobians in mandatory order: p -> v -> R.
            j_p_bg = j_p_bg + j_v_bg * dt - 0.5 * d_r_acc_skew @ j_r_bg * dt2
            j_p_ba = j_p_ba + j_v_ba * dt - 0.5 * d_r * dt2
            j_v_bg = j_v_bg - d_r_acc_skew @ j_r_bg * dt
            j_v_ba = j_v_ba - d_r * dt
            j_r_bg = d_r_m.T @ j_r_bg - j_r_m * dt

            # 3. Advance preintegrated state in order: p -> v -> R.
            d_p = d_p + d_v * dt + 0.5 * (d_r @ acc_hat) * dt2
            d_v = d_v + (d_r @ acc_hat) * dt
            d_r = d_r @ d_r_m

            dt_ij += dt
            num_steps += 1

        if num_steps == 0:
            imu_valid = False

        # Symmetrize 9x9 covariance and assemble 15x15 [dphi, dv, dp, dbg, dba].
        sigma_9 = 0.5 * (sigma_9 + sigma_9.T)
        sigma_15 = np.zeros((15, 15), dtype=np.float64)
        sigma_15[0:9, 0:9] = sigma_9
        sigma_15[9:12, 9:12] = (noise_cfg.sigma_bg_rad_s2_sqrt_hz**2) * dt_ij * eye3
        sigma_15[12:15, 12:15] = (noise_cfg.sigma_ba_m_s3_sqrt_hz**2) * dt_ij * eye3

        return ImuPreintegrationResult(
            delta_r=d_r,
            delta_v_m_s=d_v,
            delta_p_m=d_p,
            dt_ij_s=dt_ij,
            covariance_15x15=sigma_15,
            covariance_9x9=sigma_9,
            bg_bar_rad_s=bg_0,
            ba_bar_m_s2=ba_0,
            j_r_bg=j_r_bg,
            j_v_bg=j_v_bg,
            j_v_ba=j_v_ba,
            j_p_bg=j_p_bg,
            j_p_ba=j_p_ba,
            imu_valid=imu_valid,
            num_steps=num_steps,
        )

    def repropagate(
        self,
        new_bg: Float64Array,
        new_ba: Float64Array,
    ) -> ImuPreintegrationResult:
        """Re-integrate buffered raw merged samples around updated biases (Spec §4.3)."""
        return self.integrate(
            self._last_samples,
            bg_bar=new_bg,
            ba_bar=new_ba,
            cfg=self.cfg,
            imu_valid_in=self._last_imu_valid,
        )


def evaluate_imu_residual_and_jacobians(
    state_i: PoseState,
    state_j: PoseState,
    preint: ImuPreintegrationResult,
    gravity_w: Float64Array,
) -> ImuFactorEvaluation:
    """Evaluate 15-dim IMU residual and all 10 analytic Jacobian blocks (Proposal §1.7)."""
    g_w = np.asarray(gravity_w, dtype=np.float64)
    if g_w.shape != (3,) or not np.all(np.isfinite(g_w)):
        raise ValueError("gravity_w must be a finite (3,) vector")

    r_i = state_i.rotation_wb
    p_i = state_i.position_w_m
    v_i = state_i.velocity_w_m_s
    bg_i = state_i.gyro_bias_rad_s
    ba_i = state_i.acc_bias_m_s2

    r_j = state_j.rotation_wb
    p_j = state_j.position_w_m
    v_j = state_j.velocity_w_m_s
    bg_j = state_j.gyro_bias_rad_s
    ba_j = state_j.acc_bias_m_s2

    dt = preint.dt_ij_s
    dbg_i = bg_i - preint.bg_bar_rad_s
    dba_i = ba_i - preint.ba_bar_m_s2

    phi_bg = preint.j_r_bg @ dbg_i
    d_r_corr = preint.delta_r @ exp_so3(phi_bg)
    e_r = d_r_corr.T @ r_i.T @ r_j
    r_dr = log_so3(e_r)

    dv_world_in_i = r_i.T @ (v_j - v_i - g_w * dt)
    r_dv = dv_world_in_i - (preint.delta_v_m_s + preint.j_v_bg @ dbg_i + preint.j_v_ba @ dba_i)

    dp_world_in_i = r_i.T @ (p_j - p_i - v_i * dt - 0.5 * g_w * dt * dt)
    r_dp = dp_world_in_i - (preint.delta_p_m + preint.j_p_bg @ dbg_i + preint.j_p_ba @ dba_i)

    r_bg = bg_j - bg_i
    r_ba = ba_j - ba_i

    residual = np.concatenate((r_dr, r_dv, r_dp, r_bg, r_ba))

    eye3 = np.eye(3, dtype=np.float64)
    j_r_inv_rdr = right_jacobian_inv_so3(r_dr)
    j_r_phibg = right_jacobian_so3(phi_bg)

    j_phi_i = np.zeros((15, 3), dtype=np.float64)
    j_phi_i[0:3, :] = -j_r_inv_rdr @ r_j.T @ r_i
    j_phi_i[3:6, :] = skew(dv_world_in_i)
    j_phi_i[6:9, :] = skew(dp_world_in_i)

    j_p_i = np.zeros((15, 3), dtype=np.float64)
    j_p_i[6:9, :] = -r_i.T

    j_v_i = np.zeros((15, 3), dtype=np.float64)
    j_v_i[3:6, :] = -r_i.T
    j_v_i[6:9, :] = -r_i.T * dt

    j_bg_i = np.zeros((15, 3), dtype=np.float64)
    j_bg_i[0:3, :] = -j_r_inv_rdr @ e_r.T @ j_r_phibg @ preint.j_r_bg
    j_bg_i[3:6, :] = -preint.j_v_bg
    j_bg_i[6:9, :] = -preint.j_p_bg
    j_bg_i[9:12, :] = -eye3

    j_ba_i = np.zeros((15, 3), dtype=np.float64)
    j_ba_i[3:6, :] = -preint.j_v_ba
    j_ba_i[6:9, :] = -preint.j_p_ba
    j_ba_i[12:15, :] = -eye3

    j_phi_j = np.zeros((15, 3), dtype=np.float64)
    j_phi_j[0:3, :] = j_r_inv_rdr

    j_p_j = np.zeros((15, 3), dtype=np.float64)
    j_p_j[6:9, :] = r_i.T

    j_v_j = np.zeros((15, 3), dtype=np.float64)
    j_v_j[3:6, :] = r_i.T

    j_bg_j = np.zeros((15, 3), dtype=np.float64)
    j_bg_j[9:12, :] = eye3

    j_ba_j = np.zeros((15, 3), dtype=np.float64)
    j_ba_j[12:15, :] = eye3

    return ImuFactorEvaluation(
        residual=residual,
        j_phi_i=j_phi_i,
        j_p_i=j_p_i,
        j_v_i=j_v_i,
        j_bg_i=j_bg_i,
        j_ba_i=j_ba_i,
        j_phi_j=j_phi_j,
        j_p_j=j_p_j,
        j_v_j=j_v_j,
        j_bg_j=j_bg_j,
        j_ba_j=j_ba_j,
    )
