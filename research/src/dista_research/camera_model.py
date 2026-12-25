"""Camera2 intrinsics scaling, CLOCK_BOOTTIME normalization, and Brown-Conrady model."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from dista_research.vio_config import CameraIntrinsicsConfig, TimestampSource

Float64Array = NDArray[np.float64]


@dataclass(frozen=True)
class ScaledIntrinsics:
    """Stream-scaled camera intrinsics K_stream = [[fx, s, cx], [0, fy, cy], [0, 0, 1]]."""

    fx_px: float
    fy_px: float
    cx_px: float
    cy_px: float
    skew_px: float
    width_px: int
    height_px: int
    crop_region_px: tuple[float, float, float, float]

    def as_matrix(self) -> Float64Array:
        return np.array(
            [
                [self.fx_px, self.skew_px, self.cx_px],
                [0.0, self.fy_px, self.cy_px],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )


def scale_camera_intrinsics(cfg: CameraIntrinsicsConfig) -> ScaledIntrinsics:
    """Scale Camera2 sensor-array intrinsics to the output stream resolution (ADR-002 §4)."""
    w_pre, h_pre = cfg.pre_correction_active_array_size_px
    w_out = float(cfg.output_width_px)
    h_out = float(cfg.output_height_px)

    if cfg.lens_intrinsic_calibration is not None:
        fx, fy, cx, cy, skew_s = cfg.lens_intrinsic_calibration
    else:
        assert cfg.focal_length_mm is not None and cfg.physical_size_mm is not None
        w_mm, h_mm = cfg.physical_size_mm
        fx = cfg.focal_length_mm * float(w_pre) / w_mm
        fy = cfg.focal_length_mm * float(h_pre) / h_mm
        cx = 0.5 * float(w_pre)
        cy = 0.5 * float(h_pre)
        skew_s = 0.0

    if cfg.scaler_crop_region_px is not None:
        x_crop = float(cfg.scaler_crop_region_px[0])
        y_crop = float(cfg.scaler_crop_region_px[1])
        w_crop = float(cfg.scaler_crop_region_px[2])
        h_crop = float(cfg.scaler_crop_region_px[3])
    elif cfg.active_array_size_px is not None:
        x_crop = 0.0
        y_crop = 0.0
        w_crop = float(cfg.active_array_size_px[0])
        h_crop = float(cfg.active_array_size_px[1])
    else:
        x_crop = 0.0
        y_crop = 0.0
        w_crop = float(w_pre)
        h_crop = float(h_pre)

    # Center aspect-ratio crop if crop aspect differs from output stream aspect by > 1e-6.
    crop_aspect = w_crop / h_crop
    out_aspect = w_out / h_out
    if abs(crop_aspect - out_aspect) > 1e-6:
        if crop_aspect > out_aspect:
            new_w = h_crop * out_aspect
            x_crop += 0.5 * (w_crop - new_w)
            w_crop = new_w
        else:
            new_h = w_crop / out_aspect
            y_crop += 0.5 * (h_crop - new_h)
            h_crop = new_h

    s_x = w_out / w_crop
    s_y = h_out / h_crop
    return ScaledIntrinsics(
        fx_px=fx * s_x,
        fy_px=fy * s_y,
        cx_px=(cx - x_crop) * s_x,
        cy_px=(cy - y_crop) * s_y,
        skew_px=skew_s * s_x,
        width_px=cfg.output_width_px,
        height_px=cfg.output_height_px,
        crop_region_px=(x_crop, y_crop, w_crop, h_crop),
    )


def normalize_camera_timestamp_ns(
    t_cam_raw_ns: int,
    timestamp_source: TimestampSource,
    clock_offset_boottime_minus_monotonic_ns: int = 0,
) -> int:
    """Map Camera2 SENSOR_TIMESTAMP into unified CLOCK_BOOTTIME ns (ADR-001 §4)."""
    if timestamp_source == "REALTIME":
        return int(t_cam_raw_ns)
    if timestamp_source == "UNKNOWN":
        return int(t_cam_raw_ns) + int(clock_offset_boottime_minus_monotonic_ns)
    raise ValueError(f"unsupported timestamp_source: {timestamp_source}")


class CameraModel:
    """Skew-aware pinhole + Android forward Brown-Conrady distortion model (ADR-002 §4.2)."""

    def __init__(self, cfg: CameraIntrinsicsConfig) -> None:
        self.cfg = cfg
        self.intrinsics = scale_camera_intrinsics(cfg)
        self.distortion = np.asarray(cfg.lens_distortion, dtype=np.float64)
        self._identity_distortion = (
            cfg.distortion_correction_mode != "OFF" or float(np.max(np.abs(self.distortion))) == 0.0
        )

    @property
    def fx_px(self) -> float:
        return self.intrinsics.fx_px

    @property
    def fy_px(self) -> float:
        return self.intrinsics.fy_px

    @property
    def cx_px(self) -> float:
        return self.intrinsics.cx_px

    @property
    def cy_px(self) -> float:
        return self.intrinsics.cy_px

    @property
    def skew_px(self) -> float:
        return self.intrinsics.skew_px

    def pixel_to_distorted_normalized(self, uv_px: Float64Array) -> Float64Array:
        """Apply K_stream^{-1} exactly including skew s' for shape (..., 2)."""
        pts = np.asarray(uv_px, dtype=np.float64)
        if pts.shape[-1] != 2 or not np.all(np.isfinite(pts)):
            raise ValueError("uv_px must be a finite array with last dimension 2")
        y_d = (pts[..., 1] - self.cy_px) / self.fy_px
        x_d = (pts[..., 0] - self.cx_px - self.skew_px * y_d) / self.fx_px
        return np.stack((x_d, y_d), axis=-1)

    def distort_normalized(self, xy_u: Float64Array) -> Float64Array:
        """Forward Android Brown-Conrady map (x_u, y_u) -> (x_d, y_d) (ADR-002 §4.2)."""
        pts = np.asarray(xy_u, dtype=np.float64)
        if pts.shape[-1] != 2 or not np.all(np.isfinite(pts)):
            raise ValueError("xy_u must be a finite array with last dimension 2")
        if self._identity_distortion:
            return pts.copy()
        k1, k2, k3, k4, k5 = (float(c) for c in self.distortion)
        x = pts[..., 0]
        y = pts[..., 1]
        r2 = x * x + y * y
        r4 = r2 * r2
        r6 = r4 * r2
        radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6
        x_d = x * radial + 2.0 * k4 * x * y + k5 * (r2 + 2.0 * x * x)
        y_d = y * radial + k4 * (r2 + 2.0 * y * y) + 2.0 * k5 * x * y
        return np.stack((x_d, y_d), axis=-1)

    def _distort_point_and_jacobian(
        self, x_u: float, y_u: float
    ) -> tuple[float, float, float, float, float, float]:
        k1, k2, k3, k4, k5 = (float(c) for c in self.distortion)
        r2 = x_u * x_u + y_u * y_u
        r4 = r2 * r2
        r6 = r4 * r2
        radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6
        dradial_dr2 = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4
        dr_dx = 2.0 * x_u * dradial_dr2
        dr_dy = 2.0 * y_u * dradial_dr2

        x_d = x_u * radial + 2.0 * k4 * x_u * y_u + k5 * (r2 + 2.0 * x_u * x_u)
        y_d = y_u * radial + k4 * (r2 + 2.0 * y_u * y_u) + 2.0 * k5 * x_u * y_u

        j00 = radial + x_u * dr_dx + 2.0 * k4 * y_u + 6.0 * k5 * x_u
        j01 = x_u * dr_dy + 2.0 * k4 * x_u + 2.0 * k5 * y_u
        j10 = y_u * dr_dx + 2.0 * k4 * x_u + 2.0 * k5 * y_u
        j11 = radial + y_u * dr_dy + 6.0 * k4 * y_u + 2.0 * k5 * x_u
        return x_d, y_d, j00, j01, j10, j11

    def undistort_normalized(self, xy_d: Float64Array) -> Float64Array:
        """Invert Android forward Brown-Conrady via Gauss-Newton (max 10 iters, tol 1e-9 rad)."""
        pts = np.asarray(xy_d, dtype=np.float64)
        if pts.shape[-1] != 2 or not np.all(np.isfinite(pts)):
            raise ValueError("xy_d must be a finite array with last dimension 2")
        if self._identity_distortion:
            return pts.copy()

        flat = pts.reshape(-1, 2)
        out = flat.copy()
        tol = self.cfg.undistort_tol_rad
        max_iters = self.cfg.undistort_max_iters

        for idx in range(flat.shape[0]):
            xd_tgt = float(flat[idx, 0])
            yd_tgt = float(flat[idx, 1])
            xu = xd_tgt
            yu = yd_tgt
            for _ in range(max_iters):
                xd_est, yd_est, j00, j01, j10, j11 = self._distort_point_and_jacobian(xu, yu)
                ex = xd_est - xd_tgt
                ey = yd_est - yd_tgt
                det = j00 * j11 - j01 * j10
                if abs(det) < 1e-15:
                    break
                dx = (j11 * ex - j01 * ey) / det
                dy = (-j10 * ex + j00 * ey) / det
                xu -= dx
                yu -= dy
                if math.hypot(dx, dy) < tol:
                    break
            out[idx, 0] = xu
            out[idx, 1] = yu
        return out.reshape(pts.shape)

    def pixel_to_normalized(self, uv_px: Float64Array) -> Float64Array:
        """Convert pixel coordinates (..., 2) to undistorted normalized (x_u, y_u)."""
        return self.undistort_normalized(self.pixel_to_distorted_normalized(uv_px))

    def normalized_to_pixel_distorted(self, xy_u: Float64Array) -> Float64Array:
        """Project undistorted normalized (x_u, y_u) through distortion and K_stream to pixels."""
        xy_d = self.distort_normalized(xy_u)
        x_d = xy_d[..., 0]
        y_d = xy_d[..., 1]
        u = self.fx_px * x_d + self.skew_px * y_d + self.cx_px
        v = self.fy_px * y_d + self.cy_px
        return np.stack((u, v), axis=-1)
