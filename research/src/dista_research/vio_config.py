"""Typed configuration dataclasses and state structs for Module B (VIO Frontend).

All physical constants and algorithmic thresholds carry explicit units in field
names (`_hz`, `_s`, `_m`, `_rad`, `_px`, `_deg`, `_rad_s`, `_m_s2`) per
`docs/module_b_implementation_spec.md` and `docs/adr/ADR-002-plane-normal-and-vio-conventions.md`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Literal

import numpy as np
from numpy.typing import NDArray

Float64Array = NDArray[np.float64]

TimestampSource = Literal["REALTIME", "UNKNOWN"]
DistortionCorrectionMode = Literal["OFF", "FAST", "HIGH_QUALITY"]

# Default device fallback for existing realme RMX3461 schema_version: 1 recordings (ADR-002 §4).
DEFAULT_RMX3461_PRE_ARRAY: tuple[int, int] = (4000, 3000)
DEFAULT_RMX3461_SENSOR_ORIENTATION_DEG: int = 90
STANDARD_GRAVITY_M_S2: float = 9.80665


def _is_finite_float(value: float) -> bool:
    return math.isfinite(value)


@dataclass(frozen=True)
class CameraIntrinsicsConfig:
    """Camera2 intrinsics, distortion, and output stream dimensions (ADR-002 §4)."""

    output_width_px: int = 640
    output_height_px: int = 480
    # Pre-correction active array size (W_pre, H_pre) in which Camera2 intrinsics are defined.
    pre_correction_active_array_size_px: tuple[int, int] = DEFAULT_RMX3461_PRE_ARRAY
    active_array_size_px: tuple[int, int] | None = None
    scaler_crop_region_px: tuple[int, int, int, int] | None = None
    # [fx, fy, cx, cy, s] in pre-correction active array coordinates.
    lens_intrinsic_calibration: tuple[float, float, float, float, float] | None = None
    focal_length_mm: float | None = None
    physical_size_mm: tuple[float, float] | None = None
    # Android forward Brown-Conrady [k1, k2, k3, k4, k5] (API 28+).
    lens_distortion: tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)
    distortion_correction_mode: DistortionCorrectionMode = "OFF"
    sensor_orientation_deg: int = DEFAULT_RMX3461_SENSOR_ORIENTATION_DEG
    timestamp_source: TimestampSource = "REALTIME"
    undistort_max_iters: int = 10
    undistort_tol_rad: float = 1e-9

    def __post_init__(self) -> None:
        if self.output_width_px <= 0 or self.output_height_px <= 0:
            raise ValueError("output dimensions must be positive")
        w_pre, h_pre = self.pre_correction_active_array_size_px
        if w_pre <= 0 or h_pre <= 0:
            raise ValueError("pre_correction_active_array_size_px must be positive")
        if self.active_array_size_px is not None:
            w_act, h_act = self.active_array_size_px
            if w_act <= 0 or h_act <= 0:
                raise ValueError("active_array_size_px must be positive")
        if self.scaler_crop_region_px is not None:
            x_c, y_c, w_c, h_c = self.scaler_crop_region_px
            if x_c < 0 or y_c < 0 or w_c <= 0 or h_c <= 0:
                raise ValueError("scaler_crop_region_px must have x,y >= 0 and w,h > 0")
        if self.lens_intrinsic_calibration is not None:
            if not all(_is_finite_float(v) for v in self.lens_intrinsic_calibration):
                raise ValueError("lens_intrinsic_calibration must be finite")
            if (
                self.lens_intrinsic_calibration[0] <= 0.0
                or self.lens_intrinsic_calibration[1] <= 0.0
            ):
                raise ValueError("focal lengths must be positive")
        elif self.focal_length_mm is not None and self.physical_size_mm is not None:
            if not _is_finite_float(self.focal_length_mm) or self.focal_length_mm <= 0.0:
                raise ValueError("focal_length_mm must be finite and positive")
            w_mm, h_mm = self.physical_size_mm
            if not (
                _is_finite_float(w_mm) and _is_finite_float(h_mm) and w_mm > 0.0 and h_mm > 0.0
            ):
                raise ValueError("physical_size_mm must be finite and positive")
        else:
            raise ValueError(
                "provide either lens_intrinsic_calibration or both "
                "focal_length_mm and physical_size_mm"
            )
        if not all(_is_finite_float(v) for v in self.lens_distortion):
            raise ValueError("lens_distortion coefficients must be finite")
        if self.sensor_orientation_deg not in (0, 90, 180, 270):
            raise ValueError("sensor_orientation_deg must be one of {0, 90, 180, 270}")
        if self.undistort_max_iters <= 0:
            raise ValueError("undistort_max_iters must be positive")
        if not _is_finite_float(self.undistort_tol_rad) or self.undistort_tol_rad <= 0.0:
            raise ValueError("undistort_tol_rad must be finite and positive")


@dataclass(frozen=True)
class ExtrinsicConfig:
    """Rigid Camera-to-IMU extrinsics (R_bc, p_bc) and optional acoustic midpoint p_ba."""

    r_bc: Float64Array | None = None
    p_bc_m: Float64Array = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    p_ba_m: Float64Array | None = None
    sensor_orientation_deg: int = DEFAULT_RMX3461_SENSOR_ORIENTATION_DEG

    def __post_init__(self) -> None:
        if self.sensor_orientation_deg not in (0, 90, 180, 270):
            raise ValueError("sensor_orientation_deg must be one of {0, 90, 180, 270}")
        if self.r_bc is not None and (
            self.r_bc.shape != (3, 3) or not np.all(np.isfinite(self.r_bc))
        ):
            raise ValueError("r_bc must be a finite (3, 3) matrix")
        if self.p_bc_m.shape != (3,) or not np.all(np.isfinite(self.p_bc_m)):
            raise ValueError("p_bc_m must be a finite (3,) vector")
        if self.p_ba_m is not None and (
            self.p_ba_m.shape != (3,) or not np.all(np.isfinite(self.p_ba_m))
        ):
            raise ValueError("p_ba_m must be a finite (3,) vector")


@dataclass(frozen=True)
class StructureTensorConfig:
    """Structure Tensor and normalized visual covariance parameters (ADR-002 §2)."""

    sigma_px: float = 1.0
    lambda_th: float = 2500.0
    lambda_0: float = 25000.0

    def __post_init__(self) -> None:
        if not _is_finite_float(self.sigma_px) or self.sigma_px <= 0.0:
            raise ValueError("sigma_px must be finite and positive")
        if not _is_finite_float(self.lambda_th) or self.lambda_th <= 0.0:
            raise ValueError("lambda_th must be finite and positive")
        if not _is_finite_float(self.lambda_0) or self.lambda_0 < 0.0:
            raise ValueError("lambda_0 must be finite and non-negative")


@dataclass(frozen=True)
class KltConfig:
    """Pyramid, Shi-Tomasi grid bucketing, IC-KLT, and flow Huber-IRLS parameters (Spec §3)."""

    border_margin_px: int = 32
    grid_cols: int = 8
    grid_rows: int = 6
    min_feature_dist_px: int = 24
    max_features: int = 100
    k_replenish: int = 75
    k_min: int = 50
    window_radius_px: int = 7
    num_pyramid_levels: int = 3
    max_iters_per_level: int = 10
    convergence_eps_px: float = 1e-2
    tau_fb_px: float = 1.0
    flow_huber_iters: int = 5
    flow_huber_delta_rad_s: float = 0.02
    min_flow_tracks: int = 6
    kf_parallax_px: float = 12.0
    kf_max_dt_s: float = 0.160
    structure_tensor: StructureTensorConfig = field(default_factory=StructureTensorConfig)

    def __post_init__(self) -> None:
        if self.border_margin_px < 0:
            raise ValueError("border_margin_px must be non-negative")
        if self.grid_cols <= 0 or self.grid_rows <= 0:
            raise ValueError("grid dimensions must be positive")
        if self.min_feature_dist_px < 0:
            raise ValueError("min_feature_dist_px must be non-negative")
        if self.max_features <= 0 or self.k_replenish < 0 or self.k_min < 0:
            raise ValueError("feature count limits must be valid")
        if self.window_radius_px <= 0:
            raise ValueError("window_radius_px must be positive")
        if self.num_pyramid_levels <= 0 or self.max_iters_per_level <= 0:
            raise ValueError("pyramid levels and max_iters_per_level must be positive")
        if not _is_finite_float(self.convergence_eps_px) or self.convergence_eps_px <= 0.0:
            raise ValueError("convergence_eps_px must be finite and positive")
        if not _is_finite_float(self.tau_fb_px) or self.tau_fb_px <= 0.0:
            raise ValueError("tau_fb_px must be finite and positive")
        if self.flow_huber_iters <= 0 or self.min_flow_tracks < 3:
            raise ValueError("flow_huber_iters must be > 0 and min_flow_tracks >= 3")
        if not _is_finite_float(self.flow_huber_delta_rad_s) or self.flow_huber_delta_rad_s <= 0.0:
            raise ValueError("flow_huber_delta_rad_s must be finite and positive")
        if not _is_finite_float(self.kf_parallax_px) or self.kf_parallax_px <= 0.0:
            raise ValueError("kf_parallax_px must be finite and positive")
        if not _is_finite_float(self.kf_max_dt_s) or self.kf_max_dt_s <= 0.0:
            raise ValueError("kf_max_dt_s must be finite and positive")


@dataclass(frozen=True)
class ImuNoiseConfig:
    """MEMS IMU noise densities, gravity, and preintegration guard thresholds (Spec §4.3)."""

    gravity_m_s2: float = STANDARD_GRAVITY_M_S2
    sigma_g_rad_s_sqrt_hz: float = 2.0e-3
    sigma_a_m_s2_sqrt_hz: float = 2.0e-2
    sigma_bg_rad_s2_sqrt_hz: float = 2.0e-4
    sigma_ba_m_s3_sqrt_hz: float = 2.0e-3
    reprop_bg_thresh_rad_s: float = 0.05
    reprop_ba_thresh_m_s2: float = 0.5
    imu_max_gap_s: float = 0.050

    def __post_init__(self) -> None:
        fields_pos = (
            self.gravity_m_s2,
            self.sigma_g_rad_s_sqrt_hz,
            self.sigma_a_m_s2_sqrt_hz,
            self.sigma_bg_rad_s2_sqrt_hz,
            self.sigma_ba_m_s3_sqrt_hz,
            self.reprop_bg_thresh_rad_s,
            self.reprop_ba_thresh_m_s2,
            self.imu_max_gap_s,
        )
        if not all(_is_finite_float(v) and v > 0.0 for v in fields_pos):
            raise ValueError("all IMU noise and threshold parameters must be finite and positive")

    @property
    def gravity_world_m_s2(self) -> Float64Array:
        return np.array([0.0, 0.0, -self.gravity_m_s2], dtype=np.float64)


@dataclass(frozen=True)
class InitializationConfig:
    """Two-step inertial and planar initialization parameters (Spec §5.1)."""

    init_min_imu_samples: int = 50
    init_gyro_std_th_rad_s: float = 0.02
    init_gyro_mean_th_rad_s: float = 0.10
    init_acc_std_th_m_s2: float = 0.15
    init_acc_norm_th_m_s2: float = 0.50
    init_min_parallax_px: float = 8.0
    init_min_inliers: int = 12
    init_min_inlier_ratio: float = 0.6
    svd_sep_eps: float = 1e-3
    init_normal_prior_sigma_rad: float = math.radians(20.0)
    ransac_max_iters: int = 200
    ransac_reproj_thresh_px: float = 2.5

    def __post_init__(self) -> None:
        if self.init_min_imu_samples < 2:
            raise ValueError("init_min_imu_samples must be >= 2")
        if self.init_min_inliers < 4:
            raise ValueError("init_min_inliers must be >= 4")
        if not (0.0 < self.init_min_inlier_ratio <= 1.0):
            raise ValueError("init_min_inlier_ratio must be in (0, 1]")
        if self.ransac_max_iters <= 0:
            raise ValueError("ransac_max_iters must be positive")
        pos_floats = (
            self.init_gyro_std_th_rad_s,
            self.init_gyro_mean_th_rad_s,
            self.init_acc_std_th_m_s2,
            self.init_acc_norm_th_m_s2,
            self.init_min_parallax_px,
            self.svd_sep_eps,
            self.init_normal_prior_sigma_rad,
            self.ransac_reproj_thresh_px,
        )
        if not all(_is_finite_float(v) and v > 0.0 for v in pos_floats):
            raise ValueError("initialization thresholds must be finite and positive")


@dataclass(frozen=True)
class PlaneSwitchConfig:
    """Plane-switch geometric break monitoring thresholds (Spec §5.2)."""

    plane_switch_reproj_px: float = 3.0
    plane_switch_min_inliers: int = 12
    plane_switch_min_ratio: float = 0.4
    plane_switch_fail_count: int = 3

    def __post_init__(self) -> None:
        if not _is_finite_float(self.plane_switch_reproj_px) or self.plane_switch_reproj_px <= 0.0:
            raise ValueError("plane_switch_reproj_px must be finite and positive")
        if self.plane_switch_min_inliers < 4:
            raise ValueError("plane_switch_min_inliers must be >= 4")
        if not (0.0 < self.plane_switch_min_ratio <= 1.0):
            raise ValueError("plane_switch_min_ratio must be in (0, 1]")
        if self.plane_switch_fail_count <= 0:
            raise ValueError("plane_switch_fail_count must be positive")


@dataclass(frozen=True)
class VioFrontendConfig:
    """Top-level configuration bundle for Module B VIO Frontend."""

    camera: CameraIntrinsicsConfig
    extrinsics: ExtrinsicConfig = field(default_factory=ExtrinsicConfig)
    klt: KltConfig = field(default_factory=KltConfig)
    imu: ImuNoiseConfig = field(default_factory=ImuNoiseConfig)
    init: InitializationConfig = field(default_factory=InitializationConfig)
    plane_switch: PlaneSwitchConfig = field(default_factory=PlaneSwitchConfig)


@dataclass(frozen=True)
class SonarScalePrior:
    """Optional first valid Sonar echo prior for metric plane offset initialization (Spec §5.1)."""

    tau_echo_s: float
    speed_of_sound_m_s: float
    psr: float
    psr_min: float = 5.0
    is_unclipped: bool = True

    def __post_init__(self) -> None:
        if not (
            _is_finite_float(self.tau_echo_s)
            and _is_finite_float(self.speed_of_sound_m_s)
            and _is_finite_float(self.psr)
            and _is_finite_float(self.psr_min)
        ):
            raise ValueError("SonarScalePrior values must be finite")
        if self.tau_echo_s <= 0.0 or self.speed_of_sound_m_s <= 0.0:
            raise ValueError("tau_echo_s and speed_of_sound_m_s must be positive")

    @property
    def is_valid(self) -> bool:
        return self.is_unclipped and self.psr > self.psr_min


@dataclass(frozen=True)
class PlaneEstimate:
    """Hesse plane parameterization n^T P_W = d with n pointing room -> wall (ADR-002 §1)."""

    normal_w: Float64Array
    offset_m: float
    normal_prior_sigma_rad: float
    metric_scale_initialized: bool
    used_homography_init: bool

    def __post_init__(self) -> None:
        if self.normal_w.shape != (3,) or not np.all(np.isfinite(self.normal_w)):
            raise ValueError("normal_w must be a finite (3,) vector")
        if abs(float(np.linalg.norm(self.normal_w)) - 1.0) > 1e-6:
            raise ValueError("normal_w must be unit length")
        if not _is_finite_float(self.offset_m):
            raise ValueError("offset_m must be finite")
        if not _is_finite_float(self.normal_prior_sigma_rad) or self.normal_prior_sigma_rad < 0.0:
            raise ValueError("normal_prior_sigma_rad must be finite and non-negative")


@dataclass(frozen=True)
class PoseState:
    """Single keyframe kinematic and bias state x_k = (R_k, p_k, v_k, b_{g,k}, b_{a,k})."""

    rotation_wb: Float64Array
    position_w_m: Float64Array
    velocity_w_m_s: Float64Array
    gyro_bias_rad_s: Float64Array
    acc_bias_m_s2: Float64Array

    def __post_init__(self) -> None:
        if self.rotation_wb.shape != (3, 3) or not np.all(np.isfinite(self.rotation_wb)):
            raise ValueError("rotation_wb must be a finite (3, 3) matrix")
        if self.position_w_m.shape != (3,) or not np.all(np.isfinite(self.position_w_m)):
            raise ValueError("position_w_m must be a finite (3,) vector")
        if self.velocity_w_m_s.shape != (3,) or not np.all(np.isfinite(self.velocity_w_m_s)):
            raise ValueError("velocity_w_m_s must be a finite (3,) vector")
        if self.gyro_bias_rad_s.shape != (3,) or not np.all(np.isfinite(self.gyro_bias_rad_s)):
            raise ValueError("gyro_bias_rad_s must be a finite (3,) vector")
        if self.acc_bias_m_s2.shape != (3,) or not np.all(np.isfinite(self.acc_bias_m_s2)):
            raise ValueError("acc_bias_m_s2 must be a finite (3,) vector")
