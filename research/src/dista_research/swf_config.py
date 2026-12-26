"""Typed configuration dataclasses and data contracts for Module C (SWF Backend & ESKF).

All physical constants and algorithmic thresholds carry explicit units in field
names (`_s`, `_m`, `_rad`, `_mps`, `_c`, `_px`, `_rad_s`, `_m_s2`, `_sqrt_hz`) per
`docs/module_c_implementation_spec.md` (§1, §2, §9.1) and
`docs/adr/ADR-002-plane-normal-and-vio-conventions.md`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Literal

import numpy as np
from numpy.typing import NDArray

from dista_research.imu_preintegration import ImuPreintegrationResult
from dista_research.so3 import nominal_r_bc
from dista_research.sonar_dsp import SonarFrameOutput
from dista_research.vio_config import ImuNoiseConfig, PoseState
from dista_research.vio_frontend import FrontendFrameOutput

__all__ = [
    "AcousticCandidate",
    "AcousticPacket",
    "EskfConfig",
    "EskfEstimate",
    "Float64Array",
    "ImuNoiseConfig",
    "KeyframeInput",
    "MarginStrategy",
    "PlaneState",
    "PoseState",
    "ResetReason",
    "SwfConfig",
    "SwfEstimate",
    "VisualObservation",
    "acoustic_packet_from_sonar_frame",
    "keyframe_input_from_vio_frame",
]

Float64Array = NDArray[np.float64]

MarginStrategy = Literal["MARGIN_OLD", "MARGIN_SECOND_NEW"]
ResetReason = Literal[
    "NONE",
    "VISUAL_INLIER_DROP",
    "SONAR_STEP_JUMP",
    "CHI2_DOF_BLOWUP",
    "FRONTEND_FLAG",
]


def _is_finite_float(value: float) -> bool:
    return math.isfinite(value)


def _validate_vector(arr: Float64Array, shape: tuple[int, ...], name: str) -> None:
    if arr.shape != shape or not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} must be a finite array with shape {shape}")


@dataclass(frozen=True)
class SwfConfig:
    """Configuration for the Sliding-Window Factor Graph (SWF) backend (Spec §9.1)."""

    window_size: int = 10
    sigma_tau_0_s: float = 1.0e-5
    psr_min: float = 5.0
    kappa_psr: float = 10.0
    temp_default_c: float = 25.0
    sigma_temp_c: float = 4.0
    has_ambient_temp_sensor: bool = False
    sigma_px: float = 1.0
    lambda_0: float = 25000.0
    lambda_th: float = 2500.0
    huber_delta: float = 1.345
    cauchy_delta: float = 2.385
    gating_chi2_threshold: float = 9.21
    v_sign_deadzone_mps: float = 0.05
    v_doppler_gate_mps: float = 0.25
    sigma_dt_prior_s: float = 0.050
    lm_max_iters: int = 5
    lm_damp_floor: float = 1.0e-6
    lm_init_lambda: float = 1.0e-3
    lm_step_tol: float = 1.0e-7
    fej_svd_eps: float = 1.0e-8
    reset_inlier_ratio: float = 0.40
    reset_chi2_dof: float = 5.0
    reset_n_fail: int = 3
    reset_sonar_jump_tol_m: float = 0.05
    z_min_m: float = 0.15
    ray_normal_eps: float = 1.0e-3
    gauge_pos_sigma_m: float = 1.0e-4
    gauge_yaw_sigma_rad: float = 1.0e-4
    init_normal_prior_sigma_rad: float = math.radians(25.0)
    init_min_translation_m: float = 0.05
    use_collocated_approx: bool = False
    collocated_min_range_m: float = 0.60
    p_bs_m: Float64Array = field(
        default_factory=lambda: np.array([0.0, -0.07, 0.0], dtype=np.float64)
    )
    p_bm_m: Float64Array = field(
        default_factory=lambda: np.array([0.0, 0.07, 0.0], dtype=np.float64)
    )
    r_bc: Float64Array = field(default_factory=lambda: nominal_r_bc(90))
    p_bc_m: Float64Array = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    imu: ImuNoiseConfig = field(default_factory=ImuNoiseConfig)

    def __post_init__(self) -> None:
        if not (1 <= self.window_size <= 15):
            raise ValueError("window_size must be in [1, 15]")
        if self.lm_max_iters <= 0:
            raise ValueError("lm_max_iters must be positive")
        if self.reset_n_fail <= 0:
            raise ValueError("reset_n_fail must be positive")
        if not (0.0 < self.reset_inlier_ratio <= 1.0):
            raise ValueError("reset_inlier_ratio must be in (0, 1]")
        if not _is_finite_float(self.temp_default_c):
            raise ValueError("temp_default_c must be finite")
        if not _is_finite_float(self.sigma_temp_c) or self.sigma_temp_c < 0.0:
            raise ValueError("sigma_temp_c must be finite and non-negative")
        if not _is_finite_float(self.kappa_psr) or self.kappa_psr < 0.0:
            raise ValueError("kappa_psr must be finite and non-negative")
        if not _is_finite_float(self.lambda_0) or self.lambda_0 < 0.0:
            raise ValueError("lambda_0 must be finite and non-negative")
        pos_floats = (
            self.sigma_tau_0_s,
            self.psr_min,
            self.sigma_px,
            self.lambda_th,
            self.huber_delta,
            self.cauchy_delta,
            self.gating_chi2_threshold,
            self.v_sign_deadzone_mps,
            self.v_doppler_gate_mps,
            self.sigma_dt_prior_s,
            self.lm_damp_floor,
            self.lm_init_lambda,
            self.lm_step_tol,
            self.fej_svd_eps,
            self.reset_chi2_dof,
            self.reset_sonar_jump_tol_m,
            self.z_min_m,
            self.ray_normal_eps,
            self.gauge_pos_sigma_m,
            self.gauge_yaw_sigma_rad,
            self.init_normal_prior_sigma_rad,
            self.init_min_translation_m,
            self.collocated_min_range_m,
        )
        if not all(_is_finite_float(v) and v > 0.0 for v in pos_floats):
            raise ValueError("SwfConfig positive thresholds must be finite and > 0")
        _validate_vector(self.p_bs_m, (3,), "p_bs_m")
        _validate_vector(self.p_bm_m, (3,), "p_bm_m")
        _validate_vector(self.p_bc_m, (3,), "p_bc_m")
        _validate_vector(self.r_bc, (3, 3), "r_bc")

    @property
    def state_dim(self) -> int:
        return 15 * self.window_size + 4

    @property
    def p_ba_m(self) -> Float64Array:
        return 0.5 * (self.p_bs_m + self.p_bm_m)


@dataclass(frozen=True)
class EskfConfig:
    """Configuration for the Adaptive ESKF baseline/comparison filter."""

    swf: SwfConfig = field(default_factory=SwfConfig)
    dt_random_walk_s_sqrt_hz: float = 1.0e-5
    init_pos_sigma_m: float = 1.0e-4
    init_vel_sigma_mps: float = 0.05
    init_rot_sigma_rad: float = 0.02
    init_bg_sigma_rad_s: float = 0.01
    init_ba_sigma_m_s2: float = 0.1
    init_d_sigma_m: float = 0.10
    init_normal_sigma_rad: float = math.radians(25.0)
    init_dt_sigma_s: float = 0.050
    enable_stochastic_cloning: bool = True

    def __post_init__(self) -> None:
        pos_floats = (
            self.dt_random_walk_s_sqrt_hz,
            self.init_pos_sigma_m,
            self.init_vel_sigma_mps,
            self.init_rot_sigma_rad,
            self.init_bg_sigma_rad_s,
            self.init_ba_sigma_m_s2,
            self.init_d_sigma_m,
            self.init_normal_sigma_rad,
            self.init_dt_sigma_s,
        )
        if not all(_is_finite_float(v) and v > 0.0 for v in pos_floats):
            raise ValueError("EskfConfig noise and prior sigmas must be finite and positive")


@dataclass(frozen=True)
class PlaneState:
    """Hesse plane parameterization n^T x = d with parallel-transported tangent basis B_n."""

    normal_w: Float64Array
    basis_bn: Float64Array
    d_m: float

    def __post_init__(self) -> None:
        _validate_vector(self.normal_w, (3,), "normal_w")
        if abs(float(np.linalg.norm(self.normal_w)) - 1.0) > 1e-6:
            raise ValueError("normal_w must be unit length (tolerance 1e-6)")
        _validate_vector(self.basis_bn, (3, 2), "basis_bn")
        if not _is_finite_float(self.d_m):
            raise ValueError("d_m must be finite")


@dataclass(frozen=True)
class AcousticCandidate:
    """Single Doppler-cancelled Up-Down echo candidate from Module A."""

    tau_echo_s: float
    psr: float
    radial_vel_mps: float

    def __post_init__(self) -> None:
        if not (
            _is_finite_float(self.tau_echo_s)
            and _is_finite_float(self.psr)
            and _is_finite_float(self.radial_vel_mps)
        ):
            raise ValueError("AcousticCandidate values must be finite")


@dataclass(frozen=True)
class AcousticPacket:
    """Acoustic measurement packet anchored at chirp midpoint on CLOCK_BOOTTIME."""

    timestamp_boottime_ns: int
    is_unclipped: bool
    temperature_c: float | None
    candidates: tuple[AcousticCandidate, ...]

    def __post_init__(self) -> None:
        if self.temperature_c is not None and not _is_finite_float(self.temperature_c):
            raise ValueError("temperature_c must be finite when provided")


@dataclass(frozen=True)
class VisualObservation:
    """Single normalized visual feature observation between keyframes i and j."""

    track_id: int
    u_bar_i: Float64Array
    u_bar_j: Float64Array
    lambda_min: float
    fx_px: float
    fy_px: float
    covariance_2x2: Float64Array | None = None

    def __post_init__(self) -> None:
        _validate_vector(self.u_bar_i, (2,), "u_bar_i")
        _validate_vector(self.u_bar_j, (2,), "u_bar_j")
        if not _is_finite_float(self.lambda_min) or self.lambda_min < 0.0:
            raise ValueError("lambda_min must be finite and non-negative")
        if not _is_finite_float(self.fx_px) or self.fx_px <= 0.0:
            raise ValueError("fx_px must be finite and positive")
        if not _is_finite_float(self.fy_px) or self.fy_px <= 0.0:
            raise ValueError("fy_px must be finite and positive")
        if self.covariance_2x2 is not None:
            _validate_vector(self.covariance_2x2, (2, 2), "covariance_2x2")


@dataclass(frozen=True)
class KeyframeInput:
    """Per-frame/keyframe input bundle consumed by Module C backend."""

    frame_id: int
    timestamp_boottime_ns: int
    is_keyframe: bool
    imu_preint: ImuPreintegrationResult | None
    visual_observations: tuple[VisualObservation, ...]
    ref_frame_id: int | None
    gyro_at_kf_rad_s: Float64Array
    inlier_ratio_model: float = 1.0
    plane_switch_detected_frontend: bool = False
    acoustic_packet: AcousticPacket | None = None

    def __post_init__(self) -> None:
        _validate_vector(self.gyro_at_kf_rad_s, (3,), "gyro_at_kf_rad_s")
        if not _is_finite_float(self.inlier_ratio_model) or not (
            0.0 <= self.inlier_ratio_model <= 1.0
        ):
            raise ValueError("inlier_ratio_model must be finite and in [0, 1]")


@dataclass(frozen=True)
class SwfEstimate:
    """Output estimate emitted by the SWF backend after each update step."""

    initialized: bool
    timestamp_boottime_ns: int
    state: PoseState
    plane: PlaneState
    dt_clock_s: float
    d_perp_m: float
    sigma_d_m: float
    chi2_dof: float
    num_lm_iters: int
    acoustic_accepted: bool
    visual_inliers: int
    margin_strategy: MarginStrategy
    reset_triggered: bool
    reset_reason: ResetReason
    window_len: int
    # False: not a valid measurement; distance/sigma held from last observable result, if any.
    distance_valid: bool

    def __post_init__(self) -> None:
        floats = (self.dt_clock_s, self.d_perp_m, self.sigma_d_m, self.chi2_dof)
        if not all(_is_finite_float(v) for v in floats):
            raise ValueError("SwfEstimate scalar fields must be finite")
        if self.sigma_d_m < 0.0:
            raise ValueError("sigma_d_m must be non-negative")
        if self.num_lm_iters < 0 or self.visual_inliers < 0 or self.window_len < 0:
            raise ValueError("SwfEstimate counts must be non-negative")


@dataclass(frozen=True)
class EskfEstimate:
    """Output estimate emitted by the Adaptive ESKF baseline after each update step."""

    initialized: bool
    timestamp_boottime_ns: int
    state: PoseState
    plane: PlaneState
    dt_clock_s: float
    d_perp_m: float
    sigma_d_m: float
    covariance_19x19: Float64Array
    acoustic_accepted: bool
    visual_inliers: int
    clone_active: bool

    def __post_init__(self) -> None:
        floats = (self.dt_clock_s, self.d_perp_m, self.sigma_d_m)
        if not all(_is_finite_float(v) for v in floats):
            raise ValueError("EskfEstimate scalar fields must be finite")
        if self.sigma_d_m < 0.0:
            raise ValueError("sigma_d_m must be non-negative")
        _validate_vector(self.covariance_19x19, (19, 19), "covariance_19x19")
        if self.visual_inliers < 0:
            raise ValueError("visual_inliers must be non-negative")


def acoustic_packet_from_sonar_frame(
    frame: SonarFrameOutput,
    temperature_c: float | None = None,
    max_candidates: int = 8,
) -> AcousticPacket:
    """Convert a Module A `SonarFrameOutput` into a Module C `AcousticPacket`."""
    if max_candidates < 0:
        raise ValueError("max_candidates must be non-negative")
    candidates: list[AcousticCandidate] = []
    for cand in frame.candidates:
        if len(candidates) >= max_candidates:
            break
        if (
            _is_finite_float(cand.tau_echo_s)
            and _is_finite_float(cand.psr)
            and _is_finite_float(cand.radial_vel_mps)
        ):
            candidates.append(
                AcousticCandidate(
                    tau_echo_s=float(cand.tau_echo_s),
                    psr=float(cand.psr),
                    radial_vel_mps=float(cand.radial_vel_mps),
                )
            )
    return AcousticPacket(
        timestamp_boottime_ns=int(frame.timestamp_boottime_ns),
        is_unclipped=bool(frame.is_unclipped),
        temperature_c=temperature_c,
        candidates=tuple(candidates),
    )


def keyframe_input_from_vio_frame(
    frame: FrontendFrameOutput,
    ref_frame_id: int | None,
    fx_px: float,
    fy_px: float,
    gyro_at_kf_rad_s: Float64Array,
    acoustic_packet: AcousticPacket | None = None,
) -> KeyframeInput:
    """Convert a Module B `FrontendFrameOutput` into a Module C `KeyframeInput`."""
    observations = tuple(
        VisualObservation(
            track_id=int(vf.track_id),
            u_bar_i=np.asarray(vf.u_bar_i, dtype=np.float64)[:2],
            u_bar_j=np.asarray(vf.u_bar_j, dtype=np.float64)[:2],
            lambda_min=float(vf.lambda_min),
            fx_px=fx_px,
            fy_px=fy_px,
            covariance_2x2=np.asarray(vf.covariance_2x2, dtype=np.float64),
        )
        for vf in frame.visual_factors
    )
    return KeyframeInput(
        frame_id=int(frame.frame_id),
        timestamp_boottime_ns=int(frame.t_boottime_ns),
        is_keyframe=bool(frame.is_keyframe),
        imu_preint=frame.imu_preint,
        visual_observations=observations,
        ref_frame_id=ref_frame_id,
        gyro_at_kf_rad_s=np.asarray(gyro_at_kf_rad_s, dtype=np.float64),
        inlier_ratio_model=float(frame.inlier_ratio_model),
        plane_switch_detected_frontend=bool(frame.plane_switch_detected),
        acoustic_packet=acoustic_packet,
    )
