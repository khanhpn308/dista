"""Seeded 3D box-room Image Source Method (ISM) simulator for Module C (Spec §3.1-3.2, §7.2)."""

from __future__ import annotations

import math
import platform
import subprocess
from dataclasses import asdict, dataclass, field, is_dataclass
from typing import Any, Literal

import numpy as np
import scipy
from numpy.typing import NDArray

from dista_research.bounds import crlb_delay_variance_from_beta_s2, spectral_rms_bandwidth_hz
from dista_research.chirp import generate_up_chirp, speed_of_sound_mps
from dista_research.config import ChirpConfig
from dista_research.imu_preintegration import (
    ImuPreintegrationResult,
    ImuPreintegrator,
    MergedImuSample,
)
from dista_research.so3 import log_so3, rot_x, rot_y, rot_z
from dista_research.vio_config import ImuNoiseConfig, PoseState

Float64Array = NDArray[np.float64]

WallId = Literal["+z", "-z", "+x", "-x", "+y", "-y"]
ScenarioMode = Literal["excited", "static", "pure_rotation", "plane_switch"]
EchoSource = Literal["target", "ism1", "ism2", "outlier"]


def _to_jsonable(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if is_dataclass(value) and not isinstance(value, type):
        return {k: _to_jsonable(v) for k, v in asdict(value).items()}
    if isinstance(value, dict):
        return {str(k): _to_jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_jsonable(v) for v in value]
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    return value


def _git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def simulation_metadata(seed: int, config: Any) -> dict[str, Any]:
    """Return reproducible provenance dictionary for a simulation run."""
    return {
        "git_sha": _git_sha(),
        "seed": int(seed),
        "config": _to_jsonable(config),
        "python_version": platform.python_version(),
        "numpy_version": np.__version__,
        "scipy_version": scipy.__version__,
    }


@dataclass(frozen=True)
class SimPlane:
    """Hesse wall plane n^T x = d with unit normal n pointing room -> wall (ADR-002 §1)."""

    normal_w: Float64Array
    d_m: float

    def __post_init__(self) -> None:
        n = np.asarray(self.normal_w, dtype=np.float64)
        if n.shape != (3,) or not np.all(np.isfinite(n)):
            raise ValueError("normal_w must be a finite (3,) vector")
        norm = float(np.linalg.norm(n))
        if abs(norm - 1.0) > 1e-6:
            raise ValueError("normal_w must be unit length")
        if not math.isfinite(self.d_m):
            raise ValueError("d_m must be finite")

    def signed_distance_m(self, point_w: Float64Array) -> float:
        """Signed distance from point_w to plane (> 0 when point_w is on room side)."""
        return float(self.d_m - np.dot(self.normal_w, point_w))


@dataclass(frozen=True)
class SimRoomConfig:
    """Axis-aligned 3D box room geometry in world frame {W}."""

    x_min_m: float = -2.0
    x_max_m: float = 2.0
    y_min_m: float = -2.0
    y_max_m: float = 2.0
    z_min_m: float = -2.0
    z_max_m: float = 2.0
    target_wall: WallId = "+z"
    secondary_wall: WallId = "+x"

    def __post_init__(self) -> None:
        if not (self.x_min_m < self.x_max_m):
            raise ValueError("x_min_m must be < x_max_m")
        if not (self.y_min_m < self.y_max_m):
            raise ValueError("y_min_m must be < y_max_m")
        if not (self.z_min_m < self.z_max_m):
            raise ValueError("z_min_m must be < z_max_m")

    def get_wall_plane(self, wall_id: WallId) -> SimPlane:
        """Return Hesse plane (n^T x = d, n pointing room -> wall) for the named wall."""
        if wall_id == "+x":
            return SimPlane(np.array([1.0, 0.0, 0.0], dtype=np.float64), float(self.x_max_m))
        if wall_id == "-x":
            return SimPlane(np.array([-1.0, 0.0, 0.0], dtype=np.float64), float(-self.x_min_m))
        if wall_id == "+y":
            return SimPlane(np.array([0.0, 1.0, 0.0], dtype=np.float64), float(self.y_max_m))
        if wall_id == "-y":
            return SimPlane(np.array([0.0, -1.0, 0.0], dtype=np.float64), float(-self.y_min_m))
        if wall_id == "+z":
            return SimPlane(np.array([0.0, 0.0, 1.0], dtype=np.float64), float(self.z_max_m))
        if wall_id == "-z":
            return SimPlane(np.array([0.0, 0.0, -1.0], dtype=np.float64), float(-self.z_min_m))
        raise ValueError(f"Unknown wall_id: {wall_id}")

    def wall_items(self) -> list[tuple[WallId, SimPlane]]:
        """Return all 6 box room wall IDs and Hesse planes."""
        ids: tuple[WallId, ...] = ("+x", "-x", "+y", "-y", "+z", "-z")
        return [(wid, self.get_wall_plane(wid)) for wid in ids]


def reflect_point_across_plane(point_w: Float64Array, plane: SimPlane) -> Float64Array:
    """Mirror point_w across Hesse plane: s_tilde = s + 2*(d - n^T s)*n (ADR-002 §1)."""
    d_signed = plane.d_m - float(np.dot(plane.normal_w, point_w))
    return point_w + 2.0 * d_signed * plane.normal_w


def compute_ism_echoes(
    speaker_w: Float64Array,
    mic_w: Float64Array,
    room: SimRoomConfig,
    c_mps: float,
    *,
    max_order: int = 2,
) -> list[tuple[float, int, str]]:
    """Compute exact 1st-order (6) and 2nd-order (up to 18 unique) ISM reflection delays."""
    if max_order < 1 or max_order > 2:
        raise ValueError("max_order must be 1 or 2")
    if not math.isfinite(c_mps) or c_mps <= 0.0:
        raise ValueError("c_mps must be finite and positive")

    walls = room.wall_items()
    echoes: list[tuple[float, int, str]] = []

    for wid, plane in walls:
        s_img = reflect_point_across_plane(speaker_w, plane)
        dist = float(np.linalg.norm(s_img - mic_w))
        echoes.append((dist / c_mps, 1, wid))

    if max_order >= 2:
        seen_images: list[Float64Array] = []
        for i, (wid_1, plane_1) in enumerate(walls):
            s_1 = reflect_point_across_plane(speaker_w, plane_1)
            for j, (wid_2, plane_2) in enumerate(walls):
                if i == j:
                    continue
                s_2 = reflect_point_across_plane(s_1, plane_2)
                if any(float(np.linalg.norm(s_2 - prev)) < 1e-9 for prev in seen_images):
                    continue
                seen_images.append(s_2)
                dist = float(np.linalg.norm(s_2 - mic_w))
                echoes.append((dist / c_mps, 2, f"{wid_1},{wid_2}"))

    return echoes


@dataclass(frozen=True)
class SimScenarioConfig:
    """Configuration for a seeded 3D box-room SWF simulation scenario."""

    mode: ScenarioMode = "excited"
    duration_s: float = 4.0
    startup_static_s: float = 0.0
    startup_ramp_s: float = 0.4
    keyframe_rate_hz: float = 10.0
    imu_rate_hz: float = 250.0
    sonar_rate_hz: float = 6.25
    max_sonar_candidates: int = 8
    snr_out_db: float = 20.0
    sigma_tau_0_s: float | None = None
    sigma_vr_mps: float = 0.05
    wall_psr: float = 25.0
    clutter_psr_min: float = 6.0
    clutter_psr_max: float = 14.0
    psr_override: float | None = None
    is_unclipped: bool = True
    num_random_outliers: int = 1
    temp_true_c: float = 25.0
    temp_assumed_c: float = 25.0
    dt_clock_true_s: float = 0.0
    p_bs_m: Float64Array = field(
        default_factory=lambda: np.array([0.0, -0.07, 0.0], dtype=np.float64)
    )
    p_bm_m: Float64Array = field(
        default_factory=lambda: np.array([0.0, 0.07, 0.0], dtype=np.float64)
    )
    r_bc: Float64Array = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    p_bc_m: Float64Array = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    focal_length_px: float = 471.0
    sigma_px: float = 1.0
    num_visual_points: int = 40
    visual_outlier_fraction: float = 0.0
    lambda_min_value: float = 50_000.0
    lambda_0: float = 25_000.0
    white_wall: bool = False
    switch_frame_idx: int | None = None
    initial_pos_w_m: Float64Array = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    gyro_bias_true_rad_s: Float64Array = field(
        default_factory=lambda: np.zeros(3, dtype=np.float64)
    )
    acc_bias_true_m_s2: Float64Array = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    imu_noise: ImuNoiseConfig = field(default_factory=ImuNoiseConfig)
    chirp: ChirpConfig = field(default_factory=ChirpConfig)


@dataclass(frozen=True)
class SimGroundTruthFrame:
    """Ground-truth pose, active wall plane, distance, and true IMU rates at keyframe t_s."""

    frame_idx: int
    t_s: float
    pose: PoseState
    plane: SimPlane
    d_perp_m: float
    gyro_true_rad_s: Float64Array
    acc_true_m_s2: Float64Array


@dataclass(frozen=True)
class SimAcousticEcho:
    """Single simulated acoustic echo candidate in a sonar packet."""

    tau_s: float
    psr: float
    v_r_mps: float
    is_unclipped: bool
    source: EchoSource


@dataclass(frozen=True)
class SimVisualMatch:
    """Simulated normalized-coordinate visual correspondence (i -> j) on target wall."""

    frame_i: int
    frame_j: int
    point_id: int
    uv_i_norm: Float64Array
    uv_j_norm: Float64Array
    lambda_min: float
    is_outlier: bool


@dataclass(frozen=True)
class SimImuSegment:
    """Preintegrated IMU segment connecting frame_i and frame_j."""

    frame_i: int
    frame_j: int
    preintegration: ImuPreintegrationResult
    samples: tuple[MergedImuSample, ...]


@dataclass(frozen=True)
class SimFrame:
    """All ground-truth and simulated sensor observations attached to a keyframe."""

    frame_idx: int
    t_s: float
    gt: SimGroundTruthFrame
    imu_segment: SimImuSegment | None
    acoustic_echoes: tuple[SimAcousticEcho, ...]
    acoustic_t_sonar_s: float | None
    acoustic_dt_ak_s: float | None
    visual_matches: tuple[SimVisualMatch, ...]


@dataclass(frozen=True)
class SimSequence:
    """Complete simulated sequence with room geometry, config, and provenance metadata."""

    frames: tuple[SimFrame, ...]
    room: SimRoomConfig
    config: SimScenarioConfig
    metadata: dict[str, Any]


def _smoothstep(u: float) -> float:
    x = float(np.clip(u, 0.0, 1.0))
    return x * x * (3.0 - 2.0 * x)


def _trajectory_state(
    t_s: float,
    cfg: SimScenarioConfig,
    room: SimRoomConfig,
    switch_t_s: float,
) -> tuple[Float64Array, Float64Array, Float64Array, Float64Array, Float64Array]:
    """Return analytic (p_w, v_w, a_w, R_wb, omega_b) at time t_s."""
    p0 = np.asarray(cfg.initial_pos_w_m, dtype=np.float64)
    if cfg.mode == "static":
        return (
            p0.copy(),
            np.zeros(3, dtype=np.float64),
            np.zeros(3, dtype=np.float64),
            np.eye(3, dtype=np.float64),
            np.zeros(3, dtype=np.float64),
        )

    if cfg.mode == "pure_rotation":
        p_w = p0.copy()
        v_w = np.zeros(3, dtype=np.float64)
        a_w = np.zeros(3, dtype=np.float64)
        w1, w2 = 2.0 * math.pi * 0.30, 2.0 * math.pi * 0.22
        yaw = 0.28 * math.sin(w1 * t_s)
        pitch = 0.20 * math.sin(w2 * t_s)
        roll = 0.10 * math.sin(w1 * 0.7 * t_s)
        r_wb = rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)
        dt = 1e-4
        r_p = (
            rot_z(0.28 * math.sin(w1 * (t_s + dt)))
            @ rot_y(0.20 * math.sin(w2 * (t_s + dt)))
            @ rot_x(0.10 * math.sin(w1 * 0.7 * (t_s + dt)))
        )
        r_m = (
            rot_z(0.28 * math.sin(w1 * (t_s - dt)))
            @ rot_y(0.20 * math.sin(w2 * (t_s - dt)))
            @ rot_x(0.10 * math.sin(w1 * 0.7 * (t_s - dt)))
        )
        omega_b = log_so3(r_m.T @ r_p) / (2.0 * dt)
        return p_w, v_w, a_w, r_wb, omega_b

    if cfg.mode == "plane_switch":
        # Rotate smoothly from facing +z (identity) to facing secondary wall (+x: rot_y(+pi/2)).
        trans_half = 0.20
        u = _smoothstep((t_s - (switch_t_s - trans_half)) / (2.0 * trans_half))
        n_target = room.get_wall_plane(room.secondary_wall).normal_w
        yaw_end = math.atan2(float(n_target[0]), float(n_target[2]))
        angle = yaw_end * u

        dt = 1e-4
        u_p = _smoothstep(((t_s + dt) - (switch_t_s - trans_half)) / (2.0 * trans_half))
        u_m = _smoothstep(((t_s - dt) - (switch_t_s - trans_half)) / (2.0 * trans_half))
        r_wb = rot_y(angle)
        r_p = rot_y(yaw_end * u_p)
        r_m = rot_y(yaw_end * u_m)
        omega_b = log_so3(r_m.T @ r_p) / (2.0 * dt)

        wx, wy, wz = 2.0 * math.pi * 0.35, 2.0 * math.pi * 0.25, 2.0 * math.pi * 0.40
        amp = np.array([0.12, 0.08, 0.15], dtype=np.float64)
        freq = np.array([wx, wy, wz], dtype=np.float64)
        phase = np.array([0.0, 0.8, 0.3], dtype=np.float64)
        p_w = p0 + amp * np.sin(freq * t_s + phase)
        v_w = amp * freq * np.cos(freq * t_s + phase)
        a_w = -amp * freq * freq * np.sin(freq * t_s + phase)
        return p_w, v_w, a_w, r_wb, omega_b

    # Default: "excited" multi-axis trajectory. The evaluator can prepend a
    # stationary interval and C2 time warp (continuous position, velocity, acceleration).
    motion_rate = 1.0
    motion_accel = 0.0
    if cfg.startup_static_s > 0.0:
        elapsed = t_s - cfg.startup_static_s
        ramp = cfg.startup_ramp_s
        if elapsed <= 0.0:
            t_s, motion_rate = 0.0, 0.0
        elif elapsed < ramp:
            u = elapsed / ramp
            t_s = ramp * (u**3 - 0.5 * u**4)
            motion_rate = 3.0 * u**2 - 2.0 * u**3
            motion_accel = (6.0 * u - 6.0 * u**2) / ramp
        else:
            t_s = elapsed - 0.5 * ramp

    # Excited trajectory for full observability of (d_perp, n, dt).
    amp = np.array([0.22, 0.18, 0.25], dtype=np.float64)
    freq = np.array(
        [2.0 * math.pi * 0.35, 2.0 * math.pi * 0.28, 2.0 * math.pi * 0.45],
        dtype=np.float64,
    )
    phase = np.array([0.0, 0.7, 0.2], dtype=np.float64)
    p_w = p0 + amp * np.sin(freq * t_s + phase)
    v_w = amp * freq * np.cos(freq * t_s + phase)
    a_w = -amp * freq * freq * np.sin(freq * t_s + phase)

    ang_amp = np.array([0.10, 0.12, 0.14], dtype=np.float64)
    ang_freq = np.array(
        [2.0 * math.pi * 0.24, 2.0 * math.pi * 0.31, 2.0 * math.pi * 0.19],
        dtype=np.float64,
    )
    ang_phase = np.array([0.1, 0.4, 0.0], dtype=np.float64)

    def _rot_at(tau: float) -> Float64Array:
        e = ang_amp * np.sin(ang_freq * tau + ang_phase)
        return rot_z(float(e[2])) @ rot_y(float(e[1])) @ rot_x(float(e[0]))

    dt = 1e-4
    r_wb = _rot_at(t_s)
    omega_b = log_so3(_rot_at(t_s - dt).T @ _rot_at(t_s + dt)) / (2.0 * dt)
    return (
        p_w,
        v_w * motion_rate,
        a_w * motion_rate**2 + v_w * motion_accel,
        r_wb,
        omega_b * motion_rate,
    )


def _compute_sigma_tau_s(cfg: SimScenarioConfig) -> float:
    if cfg.sigma_tau_0_s is not None:
        return float(cfg.sigma_tau_0_s)
    up_chirp = generate_up_chirp(cfg.chirp)
    beta_rms = spectral_rms_bandwidth_hz(up_chirp, float(cfg.chirp.sample_rate_hz))
    snr_lin = 10.0 ** (cfg.snr_out_db / 10.0)
    return math.sqrt(crlb_delay_variance_from_beta_s2(snr_lin, beta_rms))


def _sample_wall_points(
    plane: SimPlane,
    room: SimRoomConfig,
    num_points: int,
    rng: np.random.Generator,
) -> Float64Array:
    """Sample 3D points lying on the active box-room wall plane with margin."""
    margin = 0.25
    pts = np.empty((num_points, 3), dtype=np.float64)
    n = plane.normal_w
    if abs(float(n[2])) > 0.9:
        pts[:, 0] = rng.uniform(room.x_min_m + margin, room.x_max_m - margin, size=num_points)
        pts[:, 1] = rng.uniform(room.y_min_m + margin, room.y_max_m - margin, size=num_points)
        pts[:, 2] = float(plane.d_m / n[2])
    elif abs(float(n[0])) > 0.9:
        pts[:, 0] = float(plane.d_m / n[0])
        pts[:, 1] = rng.uniform(room.y_min_m + margin, room.y_max_m - margin, size=num_points)
        pts[:, 2] = rng.uniform(room.z_min_m + margin, room.z_max_m - margin, size=num_points)
    else:
        pts[:, 0] = rng.uniform(room.x_min_m + margin, room.x_max_m - margin, size=num_points)
        pts[:, 1] = float(plane.d_m / n[1])
        pts[:, 2] = rng.uniform(room.z_min_m + margin, room.z_max_m - margin, size=num_points)
    return pts


def _project_point_norm(
    point_w: Float64Array,
    pose: PoseState,
    r_bc: Float64Array,
    p_bc_m: Float64Array,
) -> Float64Array | None:
    r_wc = pose.rotation_wb @ r_bc
    p_wc = pose.position_w_m + pose.rotation_wb @ p_bc_m
    p_c = r_wc.T @ (point_w - p_wc)
    if float(p_c[2]) <= 0.15:
        return None
    return np.array([float(p_c[0] / p_c[2]), float(p_c[1] / p_c[2])], dtype=np.float64)


def simulate_swf_sequence(
    seed: int = 42,
    room: SimRoomConfig | None = None,
    config: SimScenarioConfig | None = None,
) -> SimSequence:
    """Generate a deterministic, seeded 3D box-room SWF simulation sequence."""
    eff_room = SimRoomConfig() if room is None else room
    eff_cfg = SimScenarioConfig() if config is None else config
    if not (
        math.isfinite(eff_cfg.startup_static_s)
        and eff_cfg.startup_static_s >= 0.0
        and math.isfinite(eff_cfg.startup_ramp_s)
        and eff_cfg.startup_ramp_s > 0.0
    ):
        raise ValueError("Startup durations must be finite; ramp must be positive")
    if eff_cfg.startup_static_s > 0.0 and eff_cfg.mode != "excited":
        raise ValueError("Stationary startup is supported for the excited trajectory")
    rng = np.random.default_rng(seed)

    dt_kf = 1.0 / eff_cfg.keyframe_rate_hz
    dt_imu = 1.0 / eff_cfg.imu_rate_hz
    dt_sonar = 1.0 / eff_cfg.sonar_rate_hz
    n_frames = max(2, round(eff_cfg.duration_s * eff_cfg.keyframe_rate_hz) + 1)
    switch_idx = eff_cfg.switch_frame_idx if eff_cfg.switch_frame_idx is not None else n_frames // 2
    switch_t_s = float(switch_idx) * dt_kf

    plane_1 = eff_room.get_wall_plane(eff_room.target_wall)
    plane_2 = eff_room.get_wall_plane(eff_room.secondary_wall)
    c_true = speed_of_sound_mps(eff_cfg.temp_true_c)
    sigma_tau_s = _compute_sigma_tau_s(eff_cfg)
    g_w = eff_cfg.imu_noise.gravity_world_m_s2
    bg_true = np.asarray(eff_cfg.gyro_bias_true_rad_s, dtype=np.float64)
    ba_true = np.asarray(eff_cfg.acc_bias_true_m_s2, dtype=np.float64)

    sigma_g_d = eff_cfg.imu_noise.sigma_g_rad_s_sqrt_hz / math.sqrt(dt_imu)
    sigma_a_d = eff_cfg.imu_noise.sigma_a_m_s2_sqrt_hz / math.sqrt(dt_imu)

    # Pre-sample wall 3D points for visual correspondences.
    pts_wall_1 = _sample_wall_points(plane_1, eff_room, eff_cfg.num_visual_points, rng)
    pts_wall_2 = _sample_wall_points(plane_2, eff_room, eff_cfg.num_visual_points, rng)

    # Generate sonar packet timestamps in hardware clock.
    sonar_times = np.arange(0.0, eff_cfg.duration_s + 1e-9, dt_sonar)
    sonar_ptr = 0

    preintegrator = ImuPreintegrator(eff_cfg.imu_noise)
    frames: list[SimFrame] = []
    prev_pose: PoseState | None = None
    prev_t_s = 0.0

    for k in range(n_frames):
        t_k = float(k) * dt_kf
        active_plane = plane_2 if (eff_cfg.mode == "plane_switch" and k >= switch_idx) else plane_1
        active_wall_id: WallId = (
            eff_room.secondary_wall
            if (eff_cfg.mode == "plane_switch" and k >= switch_idx)
            else eff_room.target_wall
        )
        p_w, v_w, a_w, r_wb, omega_b = _trajectory_state(t_k, eff_cfg, eff_room, switch_t_s)
        pose_k = PoseState(
            rotation_wb=r_wb,
            position_w_m=p_w,
            velocity_w_m_s=v_w,
            gyro_bias_rad_s=bg_true.copy(),
            acc_bias_m_s2=ba_true.copy(),
        )
        p_c_k = p_w + r_wb @ eff_cfg.p_bc_m
        d_perp_m = active_plane.signed_distance_m(p_c_k)
        acc_specific_true = r_wb.T @ (a_w - g_w)
        gt_k = SimGroundTruthFrame(
            frame_idx=k,
            t_s=t_k,
            pose=pose_k,
            plane=active_plane,
            d_perp_m=d_perp_m,
            gyro_true_rad_s=omega_b,
            acc_true_m_s2=acc_specific_true,
        )

        # IMU segment from frame k-1 to frame k.
        imu_seg: SimImuSegment | None = None
        if prev_pose is not None:
            n_sub = max(2, round((t_k - prev_t_s) / dt_imu) + 1)
            sub_times = np.linspace(prev_t_s, t_k, n_sub)
            merged: list[MergedImuSample] = []
            for t_sub in sub_times:
                _, _, a_sub, r_sub, w_sub = _trajectory_state(
                    float(t_sub), eff_cfg, eff_room, switch_t_s
                )
                gyro_m = w_sub + bg_true + rng.normal(0.0, sigma_g_d, size=3)
                acc_m = r_sub.T @ (a_sub - g_w) + ba_true + rng.normal(0.0, sigma_a_d, size=3)
                merged.append(
                    MergedImuSample(
                        t_s=float(t_sub - prev_t_s),
                        gyro_rad_s=gyro_m,
                        acc_m_s2=acc_m,
                    )
                )
            # With stationary startup the estimator has no oracle bias values.
            bg_bar = np.zeros(3, dtype=np.float64) if eff_cfg.startup_static_s > 0.0 else bg_true
            ba_bar = np.zeros(3, dtype=np.float64) if eff_cfg.startup_static_s > 0.0 else ba_true
            preint = preintegrator.integrate(merged, bg_bar=bg_bar, ba_bar=ba_bar)
            imu_seg = SimImuSegment(
                frame_i=k - 1,
                frame_j=k,
                preintegration=preint,
                samples=tuple(merged),
            )

        # Attach closest sonar packet whose timestamp falls inside this keyframe's interval.
        echoes_list: list[SimAcousticEcho] = []
        t_sonar_k: float | None = None
        dt_ak_k: float | None = None
        if sonar_ptr < sonar_times.size and float(sonar_times[sonar_ptr]) <= t_k + 0.5 * dt_kf:
            while (
                sonar_ptr + 1 < sonar_times.size
                and float(sonar_times[sonar_ptr + 1]) <= t_k + 0.5 * dt_kf
            ):
                sonar_ptr += 1
            t_sonar_k = float(sonar_times[sonar_ptr])
            sonar_ptr += 1
            dt_ak_k = t_sonar_k - t_k
            # Evaluate true acoustic reflection at t_a = t_sonar + dt_clock_true.
            t_a = t_k + dt_ak_k + eff_cfg.dt_clock_true_s
            p_a, v_a, _, r_a, _ = _trajectory_state(t_a, eff_cfg, eff_room, switch_t_s)
            s_w = p_a + r_a @ eff_cfg.p_bs_m
            m_w = p_a + r_a @ eff_cfg.p_bm_m
            v_r_true = float(np.dot(active_plane.normal_w, v_a))
            ism_all = compute_ism_echoes(s_w, m_w, eff_room, c_true, max_order=2)

            target_psr = (
                float(eff_cfg.psr_override)
                if eff_cfg.psr_override is not None
                else float(eff_cfg.wall_psr)
            )
            clutter_items: list[SimAcousticEcho] = []
            for tau_ism, order, label in ism_all:
                if order == 1 and label == active_wall_id:
                    tau_meas = max(1e-5, tau_ism + float(rng.normal(0.0, sigma_tau_s)))
                    vr_meas = v_r_true + float(rng.normal(0.0, eff_cfg.sigma_vr_mps))
                    echoes_list.append(
                        SimAcousticEcho(
                            tau_s=tau_meas,
                            psr=target_psr,
                            v_r_mps=vr_meas,
                            is_unclipped=eff_cfg.is_unclipped,
                            source="target",
                        )
                    )
                else:
                    clutter_items.append(
                        SimAcousticEcho(
                            tau_s=max(1e-5, tau_ism + float(rng.normal(0.0, sigma_tau_s))),
                            psr=float(
                                rng.uniform(eff_cfg.clutter_psr_min, eff_cfg.clutter_psr_max)
                            ),
                            v_r_mps=float(rng.normal(0.0, 0.3)),
                            is_unclipped=eff_cfg.is_unclipped,
                            source="ism1" if order == 1 else "ism2",
                        )
                    )

            for _ in range(eff_cfg.num_random_outliers):
                clutter_items.append(
                    SimAcousticEcho(
                        tau_s=float(rng.uniform(0.002, 0.030)),
                        psr=float(rng.uniform(eff_cfg.clutter_psr_min, eff_cfg.clutter_psr_max)),
                        v_r_mps=float(rng.normal(0.0, 0.5)),
                        is_unclipped=eff_cfg.is_unclipped,
                        source="outlier",
                    )
                )

            rng.shuffle(clutter_items)
            remaining = max(0, eff_cfg.max_sonar_candidates - len(echoes_list))
            echoes_list.extend(clutter_items[:remaining])
            rng.shuffle(echoes_list)

        # Visual correspondences between frame k-1 and frame k on the active wall plane.
        vis_list: list[SimVisualMatch] = []
        if prev_pose is not None and not eff_cfg.white_wall:
            pts_w = (
                pts_wall_2 if (eff_cfg.mode == "plane_switch" and k >= switch_idx) else pts_wall_1
            )
            sigma_norm = (eff_cfg.sigma_px / eff_cfg.focal_length_px) * math.sqrt(
                1.0 + eff_cfg.lambda_0 / max(eff_cfg.lambda_min_value, 1.0)
            )
            for pt_id in range(pts_w.shape[0]):
                uv_i = _project_point_norm(pts_w[pt_id], prev_pose, eff_cfg.r_bc, eff_cfg.p_bc_m)
                uv_j = _project_point_norm(pts_w[pt_id], pose_k, eff_cfg.r_bc, eff_cfg.p_bc_m)
                if uv_i is None or uv_j is None:
                    continue
                is_out = bool(rng.random() < eff_cfg.visual_outlier_fraction)
                noise_j = (
                    rng.normal(0.0, 0.08, size=2) if is_out else rng.normal(0.0, sigma_norm, size=2)
                )
                vis_list.append(
                    SimVisualMatch(
                        frame_i=k - 1,
                        frame_j=k,
                        point_id=pt_id,
                        uv_i_norm=uv_i,
                        uv_j_norm=uv_j + noise_j,
                        lambda_min=float(eff_cfg.lambda_min_value),
                        is_outlier=is_out,
                    )
                )

        frames.append(
            SimFrame(
                frame_idx=k,
                t_s=t_k,
                gt=gt_k,
                imu_segment=imu_seg,
                acoustic_echoes=tuple(echoes_list),
                acoustic_t_sonar_s=t_sonar_k,
                acoustic_dt_ak_s=dt_ak_k,
                visual_matches=tuple(vis_list),
            )
        )
        prev_pose = pose_k
        prev_t_s = t_k

    return SimSequence(
        frames=tuple(frames),
        room=eff_room,
        config=eff_cfg,
        metadata=simulation_metadata(seed=seed, config=eff_cfg),
    )
