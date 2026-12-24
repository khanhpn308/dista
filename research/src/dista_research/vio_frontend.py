"""Module B stateful VIO frontend, initialization, plane-switch monitor, and Module D loader."""

from __future__ import annotations

import csv
import json
import math
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dista_research.camera_model import CameraModel, normalize_camera_timestamp_ns
from dista_research.imu_preintegration import (
    ImuPreintegrationResult,
    ImuPreintegrator,
    RawImuSample,
    merge_and_clip_imu_samples,
)
from dista_research.planar_homography import (
    compute_planar_homography,
    decompose_homography_malis_vargas,
    estimate_homography_ransac,
)
from dista_research.so3 import gravity_aligned_rotation, log_so3, nominal_r_bc
from dista_research.vio_config import (
    DEFAULT_RMX3461_PRE_ARRAY,
    DEFAULT_RMX3461_SENSOR_ORIENTATION_DEG,
    CameraIntrinsicsConfig,
    DistortionCorrectionMode,
    InitializationConfig,
    PlaneEstimate,
    PlaneSwitchConfig,
    SonarScalePrior,
    TimestampSource,
    VioFrontendConfig,
)
from dista_research.vision_klt import (
    FeatureTrack,
    FlowExpansionResult,
    build_image_pyramid,
    compute_derotated_flow_and_expansion,
    compute_visual_covariance,
    detect_features_shi_tomasi_grid,
    track_ic_klt_pyramid,
)

Float32Array = NDArray[np.float32]
Float64Array = NDArray[np.float64]
BoolArray = NDArray[np.bool_]
UInt8Array = NDArray[np.uint8]


@dataclass(frozen=True)
class InertialInitResult:
    """Output of quasi-static IMU gravity alignment & initial gyro bias estimation."""

    rotation_wb0: Float64Array
    gyro_bias_rad_s: Float64Array
    valid: bool
    is_quasi_static: bool


@dataclass(frozen=True)
class GyroBiasCalibrationResult:
    """Output of moving-window linearized gyro bias calibration (Spec §5.1)."""

    delta_bg_rad_s: Float64Array
    bg0_est_rad_s: Float64Array
    valid: bool


@dataclass(frozen=True)
class VisualFactorMeasurement:
    """Single normalized visual observation pushed from Module B to Module C."""

    track_id: int
    u_bar_i: Float64Array
    u_bar_j: Float64Array
    lambda_min: float
    covariance_2x2: Float64Array


@dataclass(frozen=True)
class FrontendFrameOutput:
    """Typed per-frame output emitted by VioFrontend."""

    frame_id: int
    t_boottime_ns: int
    is_keyframe: bool
    imu_preint: ImuPreintegrationResult | None
    visual_factors: list[VisualFactorMeasurement]
    flow: FlowExpansionResult | None
    median_derotated_parallax_px: float
    inlier_ratio_ransac: float
    inlier_ratio_model: float
    plane_switch_fail_count: int
    plane_switch_detected: bool
    num_valid_tracks: int


@dataclass(frozen=True)
class ModuleDSessionData:
    """Offline-loaded Module D camera + IMU recording (schema_version 1 or 2)."""

    schema_version: int
    session_id: str
    device_model: str
    camera_config: CameraIntrinsicsConfig
    clock_offset_boottime_minus_monotonic_ns: int
    frame_ids: list[int]
    frame_timestamps_boottime_ns: list[int]
    luma_frames: UInt8Array
    gyro_samples: list[RawImuSample]
    acc_samples: list[RawImuSample]
    used_device_fallback: bool


def initialize_imu_quasi_static(
    acc_samples: Sequence[Float64Array] | Float64Array,
    gyro_samples: Sequence[Float64Array] | Float64Array,
    cfg: InitializationConfig,
    gravity_m_s2: float = 9.80665,
) -> InertialInitResult:
    """Step 1 quasi-static inertial initialization: R_0 and b_{g,0} (Spec §5.1)."""
    eye3 = np.eye(3, dtype=np.float64)
    zero3 = np.zeros(3, dtype=np.float64)
    acc = np.asarray(acc_samples, dtype=np.float64)
    gyro = np.asarray(gyro_samples, dtype=np.float64)
    if acc.ndim != 2 or acc.shape[1] != 3 or gyro.ndim != 2 or gyro.shape[1] != 3:
        raise ValueError("acc_samples and gyro_samples must have shape (N, 3)")
    if acc.shape[0] < cfg.init_min_imu_samples or gyro.shape[0] < cfg.init_min_imu_samples:
        return InertialInitResult(eye3, zero3, valid=False, is_quasi_static=False)
    if not (np.all(np.isfinite(acc)) and np.all(np.isfinite(gyro))):
        return InertialInitResult(eye3, zero3, valid=False, is_quasi_static=False)

    gyro_mean = np.mean(gyro, axis=0)
    gyro_std_max = float(np.max(np.std(gyro, axis=0)))
    gyro_mean_norm = float(np.linalg.norm(gyro_mean))

    acc_mean = np.mean(acc, axis=0)
    acc_std_max = float(np.max(np.std(acc, axis=0)))
    acc_mean_norm = float(np.linalg.norm(acc_mean))

    is_static = (
        gyro_std_max < cfg.init_gyro_std_th_rad_s
        and gyro_mean_norm < cfg.init_gyro_mean_th_rad_s
        and acc_std_max < cfg.init_acc_std_th_m_s2
        and abs(acc_mean_norm - gravity_m_s2) < cfg.init_acc_norm_th_m_s2
    )
    if not is_static:
        return InertialInitResult(eye3, zero3, valid=False, is_quasi_static=False)

    r_0 = gravity_aligned_rotation(acc_mean)
    return InertialInitResult(
        rotation_wb0=r_0,
        gyro_bias_rad_s=gyro_mean,
        valid=True,
        is_quasi_static=True,
    )


def calibrate_gyro_bias_moving(
    pairs_r_ckp1_ck: Sequence[Float64Array],
    pairs_preint: Sequence[ImuPreintegrationResult],
    r_bc: Float64Array,
) -> GyroBiasCalibrationResult:
    """Linearized least-squares gyro bias calibration from visual/IMU rotations (Spec §5.1).

    Solves R_BC R_{C_{k+1} C_k}^T R_BC^T ~ dR_{k,k+1} Exp(J_R^bg delta_bg).
    """
    zero3 = np.zeros(3, dtype=np.float64)
    n_pairs = len(pairs_r_ckp1_ck)
    if n_pairs == 0 or n_pairs != len(pairs_preint):
        return GyroBiasCalibrationResult(zero3, zero3, valid=False)

    lhs = np.zeros((3, 3), dtype=np.float64)
    rhs = np.zeros(3, dtype=np.float64)
    bg_bar_ref = np.asarray(pairs_preint[0].bg_bar_rad_s, dtype=np.float64)
    valid_pairs = 0

    for r_ckp1_ck, preint in zip(pairs_r_ckp1_ck, pairs_preint, strict=True):
        if not preint.imu_valid:
            continue
        r_vis_body = r_bc @ np.asarray(r_ckp1_ck, dtype=np.float64).T @ r_bc.T
        err = log_so3(preint.delta_r.T @ r_vis_body)
        j_mat = preint.j_r_bg
        # Account for different linearization points if present.
        dbg_offset = np.asarray(preint.bg_bar_rad_s, dtype=np.float64) - bg_bar_ref
        err_adj = err + j_mat @ dbg_offset
        lhs += j_mat.T @ j_mat
        rhs += j_mat.T @ err_adj
        valid_pairs += 1

    if valid_pairs == 0:
        return GyroBiasCalibrationResult(zero3, bg_bar_ref.copy(), valid=False)

    # Tiny Tikhonov safeguard against pure single-axis rotation.
    s_vals = np.linalg.svd(lhs, compute_uv=False)
    if float(s_vals[-1]) < 1e-12:
        lhs += 1e-9 * np.eye(3, dtype=np.float64)
    delta_bg = np.linalg.solve(lhs, rhs)
    if not np.all(np.isfinite(delta_bg)):
        return GyroBiasCalibrationResult(zero3, bg_bar_ref.copy(), valid=False)
    return GyroBiasCalibrationResult(
        delta_bg_rad_s=delta_bg,
        bg0_est_rad_s=bg_bar_ref + delta_bg,
        valid=True,
    )


def initialize_plane(
    u_bar_i: Float64Array,
    u_bar_j: Float64Array,
    lambdas: Float64Array,
    fx_px: float,
    fy_px: float,
    r_0: Float64Array,
    p_0: Float64Array,
    r_bc: Float64Array,
    p_bc: Float64Array,
    d_r_cj_ci_imu: Float64Array,
    cfg: VioFrontendConfig,
    seed: int = 0,
    sonar_prior: SonarScalePrior | None = None,
    p_ba: Float64Array | None = None,
) -> PlaneEstimate:
    """Step 2 planar initialization with parallax/texture degeneracy fallback (Spec §5.1)."""
    r_c0 = r_0 @ r_bc
    p_c0 = p_0 + r_0 @ p_bc
    fallback_n0 = r_c0[:, 2].copy()
    fallback_n0 /= float(np.linalg.norm(fallback_n0))

    n_0 = fallback_n0
    prior_sigma = cfg.init.init_normal_prior_sigma_rad
    used_h_init = False

    ui = np.asarray(u_bar_i, dtype=np.float64)
    uj = np.asarray(u_bar_j, dtype=np.float64)
    lam = np.asarray(lambdas, dtype=np.float64)
    tex_mask = lam >= cfg.klt.structure_tensor.lambda_th
    tex_mask &= np.all(np.isfinite(ui), axis=1) & np.all(np.isfinite(uj), axis=1)

    if int(np.sum(tex_mask)) >= cfg.init.init_min_inliers:
        ui_t = ui[tex_mask]
        uj_t = uj[tex_mask]
        ones = np.ones((ui_t.shape[0], 1), dtype=np.float64)
        rot_hom = (d_r_cj_ci_imu @ np.hstack((ui_t, ones)).T).T
        pos_z = rot_hom[:, 2] > 1e-6
        if int(np.sum(pos_z)) >= cfg.init.init_min_inliers:
            ui_t = ui_t[pos_z]
            uj_t = uj_t[pos_z]
            u_rot = rot_hom[pos_z, 0:2] / rot_hom[pos_z, 2:3]
            f_eff = math.sqrt(fx_px * fy_px)
            med_parallax_px = float(np.median(np.linalg.norm(uj_t - u_rot, axis=1) * f_eff))
            if med_parallax_px >= cfg.init.init_min_parallax_px:
                ransac = estimate_homography_ransac(ui_t, uj_t, fx_px, fy_px, cfg.init, seed=seed)
                if (
                    ransac.valid
                    and ransac.num_inliers >= cfg.init.init_min_inliers
                    and ransac.inlier_ratio >= cfg.init.init_min_inlier_ratio
                ):
                    decomp = decompose_homography_malis_vargas(
                        ransac.homography,
                        ui_t[ransac.inlier_mask],
                        d_r_cj_ci_imu,
                        cfg.init,
                    )
                    if decomp.valid:
                        n_cand = r_c0 @ decomp.n_ci
                        n_cand /= float(np.linalg.norm(n_cand))
                        n_0 = n_cand
                        prior_sigma = 0.0
                        used_h_init = True

    if sonar_prior is not None and sonar_prior.is_valid:
        p_a0 = p_0 + r_0 @ p_ba if p_ba is not None else p_c0
        d_0 = 0.5 * sonar_prior.speed_of_sound_m_s * sonar_prior.tau_echo_s + float(
            np.dot(n_0, p_a0)
        )
        metric_scale = True
    else:
        d_0 = 0.0
        metric_scale = False

    return PlaneEstimate(
        normal_w=n_0,
        offset_m=d_0,
        normal_prior_sigma_rad=prior_sigma,
        metric_scale_initialized=metric_scale,
        used_homography_init=used_h_init,
    )


def evaluate_plane_switch_model(
    u_bar_i: Float64Array,
    uv_bar_j: Float64Array,
    lambdas: Float64Array,
    r_i: Float64Array,
    p_i: Float64Array,
    r_j: Float64Array,
    p_j: Float64Array,
    r_bc: Float64Array,
    p_bc: Float64Array,
    n_hat: Float64Array,
    d_hat: float,
    fx_px: float,
    fy_px: float,
    prev_fail_count: int,
    cfg: PlaneSwitchConfig,
    lambda_th: float = 2500.0,
) -> tuple[float, int, int, bool]:
    """Evaluate tracked points against predicted H_ji(X_hat) for plane-switch detection (Spec §5.2).

    Textureless frames (< plane_switch_min_inliers textured tracks) neither increment
    nor reset the consecutive failure counter.
    """
    ui = np.asarray(u_bar_i, dtype=np.float64)
    uj = np.asarray(uv_bar_j, dtype=np.float64)
    lam = np.asarray(lambdas, dtype=np.float64)
    tex_mask = lam >= lambda_th
    tex_mask &= np.all(np.isfinite(ui), axis=1) & np.all(np.isfinite(uj), axis=1)
    n_tex = int(np.sum(tex_mask))
    if n_tex < cfg.plane_switch_min_inliers:
        return 1.0, 0, prev_fail_count, False

    h_pred = compute_planar_homography(r_i, p_i, r_j, p_j, r_bc, p_bc, n_hat, d_hat)
    ui_t = ui[tex_mask]
    uj_t = uj[tex_mask]
    proj_h = (h_pred @ np.hstack((ui_t, np.ones((n_tex, 1), dtype=np.float64))).T).T
    pos_z = proj_h[:, 2] > 1e-6
    inliers = 0
    if np.any(pos_z):
        diff = uj_t[pos_z] - proj_h[pos_z, 0:2] / proj_h[pos_z, 2:3]
        err_px = np.hypot(diff[:, 0] * fx_px, diff[:, 1] * fy_px)
        inliers = int(np.sum(err_px <= cfg.plane_switch_reproj_px))

    rho = float(inliers) / float(n_tex)
    failed = rho < cfg.plane_switch_min_ratio or inliers < cfg.plane_switch_min_inliers
    new_fail_count = prev_fail_count + 1 if failed else 0
    detected = new_fail_count >= cfg.plane_switch_fail_count
    return rho, inliers, new_fail_count, detected


def should_create_keyframe(
    median_derotated_parallax_px: float,
    dt_ij_s: float,
    valid_track_count: int,
    has_texture: bool,
    cfg: VioFrontendConfig,
) -> bool:
    """Select keyframe on derotated parallax, max dt, or low feature count (Spec §5.2)."""
    if median_derotated_parallax_px >= cfg.klt.kf_parallax_px:
        return True
    if dt_ij_s >= cfg.klt.kf_max_dt_s:
        return True
    return has_texture and valid_track_count < cfg.klt.k_min


class VioFrontend:
    """Stateful Module B VIO frontend chaining pyramid, IC-KLT, IMU, flow, and plane-switch."""

    def __init__(self, cfg: VioFrontendConfig, seed: int = 0) -> None:
        self.cfg = cfg
        self.seed = seed
        self.camera = CameraModel(cfg.camera)
        self.r_bc = (
            cfg.extrinsics.r_bc.copy()
            if cfg.extrinsics.r_bc is not None
            else nominal_r_bc(cfg.extrinsics.sensor_orientation_deg)
        )
        self.p_bc = cfg.extrinsics.p_bc_m.copy()
        self.preintegrator = ImuPreintegrator(cfg.imu)

        self._next_track_id: int = 1
        self._kf_frame_id: int | None = None
        self._kf_t_ns: int | None = None
        self._kf_pyr: list[Float32Array] | None = None
        self._kf_tracks: list[FeatureTrack] = []
        self._last_pyr: list[Float32Array] | None = None
        self._last_tracks: list[FeatureTrack] = []
        self._fail_count: int = 0

    def _gyro_guess_pixels(
        self, tracks: list[FeatureTrack], d_r_cj_ci: Float64Array
    ) -> Float32Array:
        uv_i = np.array([[t.u_px, t.v_px] for t in tracks], dtype=np.float64)
        u_bar_i = self.camera.pixel_to_normalized(uv_i)
        hom = np.hstack((u_bar_i, np.ones((uv_i.shape[0], 1), dtype=np.float64)))
        rot_hom = (d_r_cj_ci @ hom.T).T
        guess = uv_i.copy()
        pos_z = rot_hom[:, 2] > 1e-6
        if np.any(pos_z):
            u_rot = rot_hom[pos_z, 0:2] / rot_hom[pos_z, 2:3]
            guess[pos_z] = self.camera.normalized_to_pixel_distorted(u_rot)
        return guess.astype(np.float32)

    def process_frame(
        self,
        frame_id: int,
        t_boottime_ns: int,
        luma_u8: UInt8Array,
        gyro_samples: Sequence[RawImuSample],
        acc_samples: Sequence[RawImuSample],
        bg_bar: Float64Array,
        ba_bar: Float64Array,
        state_i_rp: tuple[Float64Array, Float64Array] | None = None,
        state_j_rp: tuple[Float64Array, Float64Array] | None = None,
        plane_hat: PlaneEstimate | None = None,
    ) -> FrontendFrameOutput:
        """Process one Camera2 frame and associated asynchronous IMU buffer."""
        pyr_curr = build_image_pyramid(luma_u8, num_levels=self.cfg.klt.num_pyramid_levels)

        # First frame bootstraps the keyframe.
        if self._kf_t_ns is None or self._kf_pyr is None:
            tracks, self._next_track_id = detect_features_shi_tomasi_grid(
                pyr_curr[0], [], self.cfg.klt, next_track_id=self._next_track_id
            )
            self._kf_frame_id = frame_id
            self._kf_t_ns = t_boottime_ns
            self._kf_pyr = pyr_curr
            self._kf_tracks = tracks
            self._last_pyr = pyr_curr
            self._last_tracks = tracks
            return FrontendFrameOutput(
                frame_id=frame_id,
                t_boottime_ns=t_boottime_ns,
                is_keyframe=True,
                imu_preint=None,
                visual_factors=[],
                flow=None,
                median_derotated_parallax_px=0.0,
                inlier_ratio_ransac=1.0,
                inlier_ratio_model=1.0,
                plane_switch_fail_count=self._fail_count,
                plane_switch_detected=False,
                num_valid_tracks=len(tracks),
            )

        merged_imu, imu_valid = merge_and_clip_imu_samples(
            gyro_samples,
            acc_samples,
            self._kf_t_ns,
            t_boottime_ns,
            max_gap_s=self.cfg.imu.imu_max_gap_s,
        )
        preint = self.preintegrator.integrate(
            merged_imu, bg_bar, ba_bar, cfg=self.cfg.imu, imu_valid_in=imu_valid
        )
        d_r_cj_ci = self.r_bc.T @ preint.delta_r.T @ self.r_bc
        dt_ij = (t_boottime_ns - self._kf_t_ns) * 1e-9

        if self._kf_tracks:
            pts_i = np.array([[t.u_px, t.v_px] for t in self._kf_tracks], dtype=np.float32)
            init_j = (
                self._gyro_guess_pixels(self._kf_tracks, d_r_cj_ci) if preint.imu_valid else None
            )
            track_res = track_ic_klt_pyramid(
                self._kf_pyr, pyr_curr, pts_i, self.cfg.klt, init_pts_j=init_j, run_fb_check=True
            )
            valid_idx = np.nonzero(track_res.valid_mask)[0]
            kept_tracks = [
                FeatureTrack(
                    track_id=self._kf_tracks[int(i)].track_id,
                    u_px=float(track_res.pts_j_px[int(i), 0]),
                    v_px=float(track_res.pts_j_px[int(i), 1]),
                    lambda_min=float(track_res.lambda_min[int(i)]),
                )
                for i in valid_idx
            ]
            uv_i_valid = pts_i[valid_idx].astype(np.float64)
            uv_j_valid = track_res.pts_j_px[valid_idx].astype(np.float64)
            lam_valid = track_res.lambda_min[valid_idx].astype(np.float64)
            ids_valid = [self._kf_tracks[int(i)].track_id for i in valid_idx]
        else:
            kept_tracks = []
            uv_i_valid = np.empty((0, 2), dtype=np.float64)
            uv_j_valid = np.empty((0, 2), dtype=np.float64)
            lam_valid = np.empty(0, dtype=np.float64)
            ids_valid = []

        u_bar_i = (
            self.camera.pixel_to_normalized(uv_i_valid)
            if uv_i_valid.shape[0] > 0
            else np.empty((0, 2), dtype=np.float64)
        )
        u_bar_j = (
            self.camera.pixel_to_normalized(uv_j_valid)
            if uv_j_valid.shape[0] > 0
            else np.empty((0, 2), dtype=np.float64)
        )

        flow = compute_derotated_flow_and_expansion(
            u_bar_i, u_bar_j, d_r_cj_ci, dt_ij, self.cfg.klt
        )
        f_eff = math.sqrt(self.camera.fx_px * self.camera.fy_px)
        med_parallax_px = (
            float(np.median(flow.derotated_disp_norm) * f_eff)
            if flow.derotated_disp_norm.size > 0
            else 0.0
        )

        has_texture = len(self._kf_tracks) >= self.cfg.plane_switch.plane_switch_min_inliers
        is_kf = should_create_keyframe(
            med_parallax_px, dt_ij, len(kept_tracks), has_texture, self.cfg
        )

        visual_factors: list[VisualFactorMeasurement] = []
        rho_ransac = 1.0
        rho_model = 1.0
        plane_switch_detected = False

        if is_kf:
            # Local RANSAC outlier filtering for dynamic objects before emitting to Module C.
            inlier_mask = np.ones(len(ids_valid), dtype=bool)
            if len(ids_valid) >= self.cfg.init.init_min_inliers:
                ransac = estimate_homography_ransac(
                    u_bar_i,
                    u_bar_j,
                    self.camera.fx_px,
                    self.camera.fy_px,
                    self.cfg.init,
                    seed=self.seed + frame_id,
                )
                if ransac.valid:
                    inlier_mask = ransac.inlier_mask
                    rho_ransac = ransac.inlier_ratio

            for k, tid in enumerate(ids_valid):
                if not inlier_mask[k]:
                    continue
                cov = compute_visual_covariance(
                    float(lam_valid[k]),
                    self.camera.fx_px,
                    self.camera.fy_px,
                    self.cfg.klt.structure_tensor,
                )
                if cov is not None:
                    visual_factors.append(
                        VisualFactorMeasurement(
                            track_id=tid,
                            u_bar_i=u_bar_i[k],
                            u_bar_j=u_bar_j[k],
                            lambda_min=float(lam_valid[k]),
                            covariance_2x2=cov,
                        )
                    )

            if state_i_rp is not None and state_j_rp is not None and plane_hat is not None:
                rho_model, _, self._fail_count, plane_switch_detected = evaluate_plane_switch_model(
                    u_bar_i,
                    u_bar_j,
                    lam_valid,
                    state_i_rp[0],
                    state_i_rp[1],
                    state_j_rp[0],
                    state_j_rp[1],
                    self.r_bc,
                    self.p_bc,
                    plane_hat.normal_w,
                    plane_hat.offset_m,
                    self.camera.fx_px,
                    self.camera.fy_px,
                    self._fail_count,
                    self.cfg.plane_switch,
                    lambda_th=self.cfg.klt.structure_tensor.lambda_th,
                )

            # Replenish features on the new keyframe.
            new_tracks, self._next_track_id = detect_features_shi_tomasi_grid(
                pyr_curr[0], kept_tracks, self.cfg.klt, next_track_id=self._next_track_id
            )
            self._kf_frame_id = frame_id
            self._kf_t_ns = t_boottime_ns
            self._kf_pyr = pyr_curr
            self._kf_tracks = new_tracks
        elif len(kept_tracks) < self.cfg.klt.k_replenish:
            kept_tracks, self._next_track_id = detect_features_shi_tomasi_grid(
                pyr_curr[0], kept_tracks, self.cfg.klt, next_track_id=self._next_track_id
            )

        self._last_pyr = pyr_curr
        self._last_tracks = kept_tracks
        return FrontendFrameOutput(
            frame_id=frame_id,
            t_boottime_ns=t_boottime_ns,
            is_keyframe=is_kf,
            imu_preint=preint,
            visual_factors=visual_factors,
            flow=flow,
            median_derotated_parallax_px=med_parallax_px,
            inlier_ratio_ransac=rho_ransac,
            inlier_ratio_model=rho_model,
            plane_switch_fail_count=self._fail_count,
            plane_switch_detected=plane_switch_detected,
            num_valid_tracks=len(kept_tracks),
        )


def _parse_int_pair(raw: Any) -> tuple[int, int] | None:
    if isinstance(raw, list) and len(raw) == 2:
        return (int(raw[0]), int(raw[1]))
    if isinstance(raw, dict) and "width" in raw and "height" in raw:
        return (int(raw["width"]), int(raw["height"]))
    return None


def _parse_int_rect(raw: Any) -> tuple[int, int, int, int] | None:
    if isinstance(raw, list) and len(raw) == 4:
        return (int(raw[0]), int(raw[1]), int(raw[2]), int(raw[3]))
    if isinstance(raw, dict) and all(k in raw for k in ("left", "top", "right", "bottom")):
        left = int(raw["left"])
        top = int(raw["top"])
        return (left, top, int(raw["right"]) - left, int(raw["bottom"]) - top)
    return None


def load_module_d_session(
    session_dir: Path,
    device_fallback_pre_array: tuple[int, int] = DEFAULT_RMX3461_PRE_ARRAY,
    device_fallback_orientation_deg: int = DEFAULT_RMX3461_SENSOR_ORIENTATION_DEG,
) -> ModuleDSessionData:
    """Load Module D recording (`schema_version` 1 or 2) with ADR-002 RMX3461 v1 fallback."""
    meta_path = session_dir / "session_meta.json"
    frames_csv = session_dir / "camera_frames.csv"
    luma_bin = session_dir / "camera_luma.bin"
    imu_csv = session_dir / "imu.csv"

    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    schema_version = int(meta.get("schema_version", 1))
    session_id = str(meta.get("session_id", ""))
    device_model = str(meta.get("device_model", "unknown"))
    offset_ns = int(meta.get("clock_offset_boottime_minus_monotonic_ns", 0))

    cam_meta = meta.get("camera")
    if not isinstance(cam_meta, dict):
        raise ValueError("session_meta.json missing camera metadata object")

    width_px = int(cam_meta["width_px"])
    height_px = int(cam_meta["height_px"])
    ts_raw = str(cam_meta.get("timestamp_source", "REALTIME"))
    ts_source: TimestampSource = "REALTIME" if ts_raw == "REALTIME" else "UNKNOWN"

    used_fallback = False
    pre_array = _parse_int_pair(cam_meta.get("pre_correction_active_array_size"))
    if pre_array is None:
        pre_array = device_fallback_pre_array
        used_fallback = True
    active_array = _parse_int_pair(cam_meta.get("active_array_size"))
    crop_region = _parse_int_rect(cam_meta.get("scaler_crop_region"))

    orient_raw = cam_meta.get("sensor_orientation_deg")
    if orient_raw is None:
        orient_deg = device_fallback_orientation_deg
        used_fallback = True
    else:
        orient_deg = int(orient_raw)

    dist_mode_raw = str(cam_meta.get("distortion_correction_mode", "OFF"))
    dist_mode: DistortionCorrectionMode = (
        "FAST"
        if dist_mode_raw == "FAST"
        else ("HIGH_QUALITY" if dist_mode_raw == "HIGH_QUALITY" else "OFF")
    )

    intr_list = cam_meta.get("lens_intrinsic_calibration") or []
    intr_tuple: tuple[float, float, float, float, float] | None = None
    if len(intr_list) == 5:
        intr_tuple = (
            float(intr_list[0]),
            float(intr_list[1]),
            float(intr_list[2]),
            float(intr_list[3]),
            float(intr_list[4]),
        )

    focal_list = cam_meta.get("focal_lengths_mm") or []
    focal_mm = float(focal_list[0]) if len(focal_list) > 0 else None
    phys_pair = cam_meta.get("physical_size_mm")
    phys_mm: tuple[float, float] | None = None
    if isinstance(phys_pair, list) and len(phys_pair) == 2:
        phys_mm = (float(phys_pair[0]), float(phys_pair[1]))
    elif isinstance(phys_pair, dict) and "width" in phys_pair and "height" in phys_pair:
        phys_mm = (float(phys_pair["width"]), float(phys_pair["height"]))

    dist_list = cam_meta.get("lens_distortion") or []
    if len(dist_list) == 5:
        dist_tuple = (
            float(dist_list[0]),
            float(dist_list[1]),
            float(dist_list[2]),
            float(dist_list[3]),
            float(dist_list[4]),
        )
    else:
        dist_tuple = (0.0, 0.0, 0.0, 0.0, 0.0)

    cam_cfg = CameraIntrinsicsConfig(
        output_width_px=width_px,
        output_height_px=height_px,
        pre_correction_active_array_size_px=pre_array,
        active_array_size_px=active_array,
        scaler_crop_region_px=crop_region,
        lens_intrinsic_calibration=intr_tuple,
        focal_length_mm=focal_mm,
        physical_size_mm=phys_mm,
        lens_distortion=dist_tuple,
        distortion_correction_mode=dist_mode,
        sensor_orientation_deg=orient_deg,
        timestamp_source=ts_source,
    )

    frame_ids: list[int] = []
    frame_ts_ns: list[int] = []
    with frames_csv.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            fid = int(row["frame_id"])
            t_raw = int(row["t_boottime_ns"])
            frame_ids.append(fid)
            frame_ts_ns.append(normalize_camera_timestamp_ns(t_raw, ts_source, offset_ns))

    raw_luma = np.fromfile(luma_bin, dtype=np.uint8)
    expected_bytes = len(frame_ids) * width_px * height_px
    if raw_luma.size != expected_bytes:
        raise ValueError(
            f"camera_luma.bin size mismatch: got {raw_luma.size}, expected {expected_bytes}"
        )
    luma_frames = raw_luma.reshape((len(frame_ids), height_px, width_px))

    gyro_samples: list[RawImuSample] = []
    acc_samples: list[RawImuSample] = []
    with imu_csv.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            s_type = row["sensor_type"].strip()
            t_ns = int(row["t_boottime_ns"])
            xyz = np.array([float(row["x"]), float(row["y"]), float(row["z"])], dtype=np.float64)
            if s_type == "gyro":
                gyro_samples.append(RawImuSample(t_ns=t_ns, sensor_type="gyro", xyz=xyz))
            elif s_type == "acc":
                acc_samples.append(RawImuSample(t_ns=t_ns, sensor_type="acc", xyz=xyz))

    return ModuleDSessionData(
        schema_version=schema_version,
        session_id=session_id,
        device_model=device_model,
        camera_config=cam_cfg,
        clock_offset_boottime_minus_monotonic_ns=offset_ns,
        frame_ids=frame_ids,
        frame_timestamps_boottime_ns=frame_ts_ns,
        luma_frames=luma_frames,
        gyro_samples=gyro_samples,
        acc_samples=acc_samples,
        used_device_fallback=used_fallback,
    )
