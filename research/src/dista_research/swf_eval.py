"""Reproducible Monte-Carlo NEES / CRLB / ZZB evaluator for Module C (Spec §7.2, §9.2, §9.4)."""

from __future__ import annotations

import argparse
import json
import math
import os
import platform
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Any, Literal

import numpy as np
import scipy
from scipy.stats import chi2

from dista_research.adaptive_eskf import AdaptiveEskf
from dista_research.bounds import (
    crlb_delay_variance_from_beta_s2,
    delay_std_to_distance_m,
    spectral_rms_bandwidth_hz,
    zzb_delay_variance_from_beta_s2,
)
from dista_research.chirp import generate_up_chirp, speed_of_sound_mps
from dista_research.config import ChirpConfig, SonarDspConfig
from dista_research.so3 import s2_tangent_basis
from dista_research.swf_backend import SwfBackend, gate_acoustic_candidates
from dista_research.swf_config import (
    AcousticCandidate,
    AcousticPacket,
    EskfConfig,
    Float64Array,
    KeyframeInput,
    PlaneState,
    SwfConfig,
    SwfEstimate,
    VisualObservation,
)
from dista_research.swf_sim import (
    SimFrame,
    SimRoomConfig,
    SimScenarioConfig,
    SimSequence,
    _to_jsonable,
    simulate_swf_sequence,
)

DEFAULT_SNR_DB_LIST: tuple[float, ...] = (-5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0)
DEFAULT_N_TRIALS: int = 100
DEFAULT_SEED: int = 20261225
DEFAULT_DURATION_S: float = 5.0
DEFAULT_STATIC_BOOTSTRAP_S: float = 0.4
DEFAULT_CLOCK_OFFSET_S: float = 0.010
BootstrapMode = Literal["sensor", "oracle"]
DEFAULT_KEYFRAME_RATE_HZ: float = 10.0
DEFAULT_NUM_VISUAL_POINTS: int = 8
DEFAULT_LM_MAX_ITERS: int = 4


def _git_sha() -> str:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL
        ).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


@dataclass(frozen=True)
class EstimatorMetrics:
    """Per-SNR accuracy and consistency metrics for one estimator."""

    rmse_d_m: float
    mae_d_m: float
    p95_d_m: float
    normal_angle_err_deg: float
    outlier_rate: float
    nees_mean: float
    nees_ci95_low: float
    nees_ci95_high: float
    in_nees_95_bounds: bool


@dataclass(frozen=True)
class SnrEvalPoint:
    """Matched SWF vs ESKF evaluation summary at a single SNR level."""

    snr_out_db: float
    n_trials: int
    sigma_tau_s: float
    crlb_d_m: float
    zzb_d_m: float
    zzb_wide_d_m: float
    zzb_gated_d_m: float
    t_gate_wide_s: float
    t_gate_gated_s: float
    swf: EstimatorMetrics | None
    eskf: EstimatorMetrics | None
    swf_successes: int
    eskf_successes: int
    failures: dict[str, int]
    swf_marginalizations: int
    swf_trials_with_marginalization: int
    swf_resets: int
    swf_processed_frames: int
    swf_unobservable_frames: int


@dataclass(frozen=True)
class MonteCarloEvalReport:
    """Full reproducible Monte-Carlo NEES/CRLB/ZZB evaluation report."""

    git_sha: str
    seed: int
    python_version: str
    numpy_version: str
    scipy_version: str
    beta_rms_hz: float
    temperature_known: bool
    config: dict[str, Any]
    points: tuple[SnrEvalPoint, ...]


def _normal_angle_error_deg(n_est: Float64Array, n_true: Float64Array) -> float:
    cos_ang = float(np.clip(np.dot(n_est, n_true), -1.0, 1.0))
    return math.degrees(math.acos(cos_ang))


def _summarize_metrics(
    err_d: Float64Array,
    d_true: Float64Array,
    sigma_d: Float64Array,
    ang_err_deg: Float64Array,
) -> EstimatorMetrics:
    n = int(err_d.size)
    if n <= 0:
        raise ValueError("Cannot summarize empty trial metrics")
    abs_err = np.abs(err_d)
    outlier_thresh = np.maximum(0.05, 0.05 * np.abs(d_true))
    nees_vals = (err_d * err_d) / np.maximum(sigma_d * sigma_d, 1.0e-18)
    ci_low = float(chi2.ppf(0.025, df=n) / n)
    ci_high = float(chi2.ppf(0.975, df=n) / n)
    nees_mean = float(np.mean(nees_vals))
    return EstimatorMetrics(
        rmse_d_m=float(np.sqrt(np.mean(err_d * err_d))),
        mae_d_m=float(np.mean(abs_err)),
        p95_d_m=float(np.percentile(abs_err, 95)),
        normal_angle_err_deg=float(np.mean(ang_err_deg)),
        outlier_rate=float(np.mean(abs_err > outlier_thresh)),
        nees_mean=nees_mean,
        nees_ci95_low=ci_low,
        nees_ci95_high=ci_high,
        in_nees_95_bounds=bool(ci_low <= nees_mean <= ci_high),
    )


def _frame_to_acoustic_packet(
    frame: SimFrame, temp_assumed_c: float | None
) -> AcousticPacket | None:
    if frame.acoustic_t_sonar_s is None or not frame.acoustic_echoes:
        return None
    is_unclipped = all(e.is_unclipped for e in frame.acoustic_echoes)
    candidates = tuple(
        AcousticCandidate(
            tau_echo_s=float(e.tau_s),
            psr=float(e.psr),
            radial_vel_mps=float(e.v_r_mps),
        )
        for e in frame.acoustic_echoes
    )
    return AcousticPacket(
        timestamp_boottime_ns=round(frame.acoustic_t_sonar_s * 1.0e9),
        is_unclipped=is_unclipped,
        temperature_c=temp_assumed_c,
        candidates=candidates,
    )


def _frame_to_visual_obs(frame: SimFrame, focal_length_px: float) -> tuple[VisualObservation, ...]:
    return tuple(
        VisualObservation(
            track_id=int(m.point_id),
            u_bar_i=m.uv_i_norm,
            u_bar_j=m.uv_j_norm,
            lambda_min=float(m.lambda_min),
            fx_px=focal_length_px,
            fy_px=focal_length_px,
        )
        for m in frame.visual_matches
    )


def _measured_gyro(frame: SimFrame) -> Float64Array:
    if frame.imu_segment is None or not frame.imu_segment.samples:
        return np.zeros(3, dtype=np.float64)
    return frame.imu_segment.samples[-1].gyro_rad_s.copy()


def _bootstrap(
    swf: SwfBackend, seq: SimSequence, temp_assumed_c: float | None, mode: BootstrapMode
) -> tuple[int, SwfEstimate]:
    """Return a shared initial estimate; sensor mode never reads truth."""
    if mode == "oracle":
        f0 = seq.frames[0]
        plane = PlaneState(
            f0.gt.plane.normal_w.copy(),
            s2_tangent_basis(f0.gt.plane.normal_w),
            float(f0.gt.plane.d_m),
        )
        return 0, swf.initialize_static(
            f0.gt.pose,
            plane,
            t_ns=round(f0.t_s * 1e9),
            frame_id=f0.frame_idx,
            init_dt_clock_s=seq.config.dt_clock_true_s,
            normal_prior_sigma_rad=swf.cfg.init_normal_prior_sigma_rad,
            d_prior_sigma_m=0.10,
        )
    static_frames = [f for f in seq.frames if f.t_s <= seq.config.startup_static_s + 1e-9]
    if len(static_frames) < 2:
        raise ValueError("Sensor bootstrap requires a stationary IMU interval")
    samples = [
        sample
        for f in static_frames[1:]
        if f.imu_segment is not None
        for sample in f.imu_segment.samples
    ]
    # Use the latest valid stationary sonar packet, without its simulated source label.
    pkt = next(
        (
            p
            for f in reversed(static_frames)
            if (p := _frame_to_acoustic_packet(f, temp_assumed_c)) is not None
            and p.is_unclipped
            and p.candidates
        ),
        None,
    )
    last = static_frames[-1]
    ok, est = swf.bootstrap_from_observations(
        [s.acc_m_s2 for s in samples],
        [s.gyro_rad_s for s in samples],
        (),
        np.eye(3, dtype=np.float64),
        seq.config.focal_length_px,
        seq.config.focal_length_px,
        pkt,
        round(last.t_s * 1e9),
        frame_id=last.frame_idx,
    )
    if not ok or est is None:
        raise ValueError("Stationary sensor bootstrap failed")
    return last.frame_idx, est


def _run_eskf_trial(
    seq: SimSequence,
    swf_cfg: SwfConfig,
    temp_assumed_c: float | None,
    start_idx: int,
    initial: SwfEstimate,
) -> tuple[float, float, float, float]:
    """Adaptive ESKF uses the same initial state and measurements as SWF."""
    eskf = AdaptiveEskf(EskfConfig(swf=swf_cfg))
    eskf.initialize(
        initial.state,
        initial.plane,
        initial.timestamp_boottime_ns,
        init_dt_clock_s=initial.dt_clock_s,
    )
    for frame in seq.frames[start_idx + 1 :]:
        eskf.clone_pose()
        if frame.imu_segment is not None:
            eskf.predict_from_preintegration(frame.imu_segment.preintegration)
        vis_obs = _frame_to_visual_obs(frame, seq.config.focal_length_px)
        if vis_obs:
            eskf.update_visual(vis_obs)
        eskf.marginalize_clone()
        pkt = _frame_to_acoustic_packet(frame, temp_assumed_c)
        if pkt is not None and frame.acoustic_dt_ak_s is not None:
            eskf.update_acoustic(pkt, float(frame.acoustic_dt_ak_s), _measured_gyro(frame))

    est = eskf.current_estimate()
    gt_last = seq.frames[-1].gt
    ang_deg = _normal_angle_error_deg(est.plane.normal_w, gt_last.plane.normal_w)
    return float(est.d_perp_m), float(gt_last.d_perp_m), float(est.sigma_d_m), ang_deg


def _compute_zzb_bounds(
    snr_lin: float,
    beta_rms_hz: float,
    c_mps: float,
    t_gate_wide_s: float,
    t_gate_gated_s: float,
) -> tuple[float, float, float]:
    crlb_s = math.sqrt(crlb_delay_variance_from_beta_s2(snr_lin, beta_rms_hz))
    zzb_wide_s = math.sqrt(zzb_delay_variance_from_beta_s2(snr_lin, beta_rms_hz, t_gate_wide_s))
    zzb_gated_s = math.sqrt(zzb_delay_variance_from_beta_s2(snr_lin, beta_rms_hz, t_gate_gated_s))
    return (
        delay_std_to_distance_m(crlb_s, c_mps),
        delay_std_to_distance_m(zzb_wide_s, c_mps),
        delay_std_to_distance_m(zzb_gated_s, c_mps),
    )


def _frame_to_keyframes(
    seq: SimSequence,
    temp_assumed_c: float | None,
) -> list[KeyframeInput]:
    t0_ns = 0
    kfs: list[KeyframeInput] = []
    for frame in seq.frames:
        t_ns = t0_ns + round(frame.t_s * 1.0e9)
        pkt = _frame_to_acoustic_packet(frame, temp_assumed_c)
        vis_obs = _frame_to_visual_obs(frame, seq.config.focal_length_px)
        kfs.append(
            KeyframeInput(
                frame_id=int(frame.frame_idx),
                timestamp_boottime_ns=t_ns,
                is_keyframe=True,
                imu_preint=(
                    frame.imu_segment.preintegration if frame.imu_segment is not None else None
                ),
                visual_observations=vis_obs,
                ref_frame_id=(int(frame.frame_idx) - 1 if frame.frame_idx > 0 else None),
                gyro_at_kf_rad_s=_measured_gyro(frame),
                inlier_ratio_model=1.0,
                plane_switch_detected_frontend=False,
                acoustic_packet=pkt,
            )
        )
    return kfs


def _run_swf_trial(
    seq: SimSequence,
    swf_cfg: SwfConfig,
    temp_assumed_c: float | None,
    swf: SwfBackend,
    start_idx: int,
    initial: SwfEstimate,
) -> tuple[tuple[float, float, float, float] | None, list[float], int, int, int, int]:
    """Run SWF and count actual marginalizations, resets and unobservable updates."""
    kfs = _frame_to_keyframes(seq, temp_assumed_c)
    sigma_innov_list: list[float] = []
    est = initial
    marginalizations = 0
    resets = 0
    processed_frames = unobservable_frames = 0

    for kf in kfs[start_idx + 1 :]:
        previous_len = swf.window_len
        if kf.acoustic_packet is not None and swf.window_len > 0 and swf.plane is not None:
            prev_wf = swf._window[-1]
            pred_state = swf._predict_state_from_imu(prev_wf.state, kf.imu_preint)
            pred_cov_19 = swf._predicted_gating_cov_19(prev_wf, kf.imu_preint)
            dt_ak_s = (kf.acoustic_packet.timestamp_boottime_ns - kf.timestamp_boottime_ns) * 1.0e-9
            prev_dt_s = (
                (kf.acoustic_packet.timestamp_boottime_ns - swf._prev_accepted_t_ns) * 1.0e-9
                if swf._prev_accepted_t_ns is not None
                else None
            )
            gating = gate_acoustic_candidates(
                pred_state,
                swf.plane,
                swf.dt_clock_s,
                pred_cov_19,
                kf.acoustic_packet,
                dt_ak_s,
                kf.gyro_at_kf_rad_s,
                swf._prev_accepted_tau_s,
                prev_dt_s,
                swf_cfg,
            )
            if math.isfinite(gating.innovation_s2) and gating.innovation_s2 > 0.0:
                sigma_innov_list.append(math.sqrt(gating.innovation_s2))
        est = swf.process_keyframe(kf)
        processed_frames += 1
        unobservable_frames += int(not est.distance_valid)
        if est.reset_triggered:
            resets += 1
        elif previous_len + 1 > est.window_len:
            marginalizations += 1

    if not est.distance_valid:
        return (
            None,
            sigma_innov_list,
            marginalizations,
            resets,
            processed_frames,
            unobservable_frames,
        )
    gt_last = seq.frames[-1].gt
    ang_deg = _normal_angle_error_deg(est.plane.normal_w, gt_last.plane.normal_w)
    return (
        (float(est.d_perp_m), float(gt_last.d_perp_m), float(est.sigma_d_m), ang_deg),
        sigma_innov_list,
        marginalizations,
        resets,
        processed_frames,
        unobservable_frames,
    )


def _init_worker_threads() -> None:
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    os.environ["OMP_NUM_THREADS"] = "1"
    os.environ["MKL_NUM_THREADS"] = "1"


@dataclass(frozen=True)
class _TrialResult:
    swf: tuple[float, float, float, float] | None
    eskf: tuple[float, float, float, float] | None
    innov_stds: list[float]
    marginalizations: int
    resets: int
    processed_frames: int
    unobservable_frames: int
    failures: tuple[str, ...]


def _checked_metrics(
    values: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    if not all(math.isfinite(v) for v in values) or values[2] <= 0.0:
        raise ValueError("Non-finite estimate or nonpositive distance uncertainty")
    return values[0] - values[1], values[1], values[2], values[3]


def _eval_single_trial(
    args: tuple[int, SimRoomConfig, SimScenarioConfig, SwfConfig, float | None, BootstrapMode],
) -> _TrialResult:
    trial_seed, room_cfg, sim_cfg, swf_cfg, temp_assumed_c, mode = args
    seq = simulate_swf_sequence(seed=trial_seed, room=room_cfg, config=sim_cfg)
    swf = SwfBackend(swf_cfg)
    try:
        start_idx, initial = _bootstrap(swf, seq, temp_assumed_c, mode)
    except (ValueError, RuntimeError, ArithmeticError, np.linalg.LinAlgError) as exc:
        return _TrialResult(None, None, [], 0, 0, 0, 0, (f"bootstrap:{type(exc).__name__}:{exc}",))
    failures: list[str] = []
    swf_r = eskf_r = None
    innov_stds: list[float] = []
    marginalizations = resets = processed_frames = unobservable_frames = 0
    try:
        (
            values,
            innov_stds,
            marginalizations,
            resets,
            processed_frames,
            unobservable_frames,
        ) = _run_swf_trial(seq, swf_cfg, temp_assumed_c, swf, start_idx, initial)
        if values is None:
            failures.append("swf:final distance unobservable")
        else:
            swf_r = _checked_metrics(values)
    except (ValueError, RuntimeError, ArithmeticError, np.linalg.LinAlgError) as exc:
        failures.append(f"swf:{type(exc).__name__}:{exc}")
    try:
        eskf_r = _checked_metrics(_run_eskf_trial(seq, swf_cfg, temp_assumed_c, start_idx, initial))
    except (ValueError, RuntimeError, ArithmeticError, np.linalg.LinAlgError) as exc:
        failures.append(f"eskf:{type(exc).__name__}:{exc}")
    return _TrialResult(
        swf_r,
        eskf_r,
        innov_stds,
        marginalizations,
        resets,
        processed_frames,
        unobservable_frames,
        tuple(failures),
    )


def _summarize_trials(rows: list[tuple[float, float, float, float]]) -> EstimatorMetrics | None:
    if not rows:
        return None
    values = np.asarray(rows, dtype=np.float64)
    return _summarize_metrics(values[:, 0], values[:, 1], values[:, 2], values[:, 3])


def run_monte_carlo_snr_eval(
    snr_db_list: tuple[float, ...] = DEFAULT_SNR_DB_LIST,
    n_trials: int = DEFAULT_N_TRIALS,
    seed: int = DEFAULT_SEED,
    temperature_known: bool = True,
    *,
    duration_s: float = DEFAULT_DURATION_S,
    keyframe_rate_hz: float = DEFAULT_KEYFRAME_RATE_HZ,
    num_visual_points: int = DEFAULT_NUM_VISUAL_POINTS,
    lm_max_iters: int = DEFAULT_LM_MAX_ITERS,
    max_workers: int | None = None,
    bootstrap_mode: BootstrapMode = "sensor",
    clock_offset_s: float = DEFAULT_CLOCK_OFFSET_S,
) -> MonteCarloEvalReport:
    """Run matched Monte-Carlo SNR sweep comparing SwfBackend and AdaptiveEskf."""
    if n_trials < 1:
        raise ValueError("n_trials must be >= 1")
    if not snr_db_list or not all(math.isfinite(s) for s in snr_db_list):
        raise ValueError("snr_db_list must be non-empty and finite")
    if bootstrap_mode not in ("sensor", "oracle"):
        raise ValueError("Invalid bootstrap mode")
    if (
        not math.isfinite(duration_s)
        or duration_s <= 0.0
        or not math.isfinite(keyframe_rate_hz)
        or keyframe_rate_hz <= 0.0
    ):
        raise ValueError("Duration and keyframe rate must be finite and positive")
    if not math.isfinite(clock_offset_s):
        raise ValueError("Clock offset must be finite")
    startup_s = DEFAULT_STATIC_BOOTSTRAP_S if bootstrap_mode == "sensor" else 0.0
    if bootstrap_mode == "sensor" and (
        round(startup_s * keyframe_rate_hz) < 1 or duration_s <= startup_s
    ):
        raise ValueError("Sensor bootstrap needs at least one stationary segment before motion")

    beta_rms_hz, c_mps, t_gate_wide_s = _reference_constants()
    master_rng = np.random.default_rng(seed)
    points: list[SnrEvalPoint] = []
    room_cfg = SimRoomConfig(
        x_min_m=-3.0,
        x_max_m=3.0,
        y_min_m=-2.5,
        y_max_m=2.5,
        z_min_m=-2.0,
        z_max_m=2.0,
    )
    base_sim_cfg = SimScenarioConfig(
        mode="excited",
        duration_s=duration_s,
        keyframe_rate_hz=keyframe_rate_hz,
        num_visual_points=num_visual_points,
        startup_static_s=startup_s,
        dt_clock_true_s=clock_offset_s,
        gyro_bias_true_rad_s=np.array([0.004, -0.003, 0.002], dtype=np.float64),
        acc_bias_true_m_s2=np.array([0.02, -0.03, 0.01], dtype=np.float64),
    )
    config_by_snr: list[dict[str, Any]] = []
    eff_workers = (
        max(1, min(os.cpu_count() or 1, n_trials))
        if max_workers is None
        else max(1, min(max_workers, n_trials))
    )
    pool_ctx = (
        ProcessPoolExecutor(max_workers=eff_workers, initializer=_init_worker_threads)
        if eff_workers > 1
        else nullcontext(None)
    )

    with pool_ctx as pool:
        for snr_db in snr_db_list:
            snr_lin = 10.0 ** (float(snr_db) / 10.0)
            sigma_tau_s = math.sqrt(crlb_delay_variance_from_beta_s2(snr_lin, beta_rms_hz))
            temp_assumed_c: float | None = base_sim_cfg.temp_true_c if temperature_known else None

            swf_cfg = SwfConfig(
                window_size=10,
                sigma_tau_0_s=sigma_tau_s,
                has_ambient_temp_sensor=temperature_known,
                lm_max_iters=lm_max_iters,
                r_bc=base_sim_cfg.r_bc.copy(),
                p_bc_m=base_sim_cfg.p_bc_m.copy(),
                p_bs_m=base_sim_cfg.p_bs_m.copy(),
                p_bm_m=base_sim_cfg.p_bm_m.copy(),
                sigma_px=base_sim_cfg.sigma_px,
                imu=base_sim_cfg.imu_noise,
            )
            sim_cfg = replace(
                base_sim_cfg,
                snr_out_db=float(snr_db),
                sigma_tau_0_s=sigma_tau_s,
                lambda_0=swf_cfg.lambda_0,
            )
            config_by_snr.append(
                {
                    "snr_db": float(snr_db),
                    "sim": _to_jsonable(sim_cfg),
                    "swf": _to_jsonable(swf_cfg),
                    "eskf": _to_jsonable(EskfConfig(swf=swf_cfg)),
                }
            )
            swf_rows: list[tuple[float, float, float, float]] = []
            eskf_rows: list[tuple[float, float, float, float]] = []
            failures: dict[str, int] = {}
            all_sigma_innov: list[float] = []
            marginalizations = trials_with_marginalization = resets = 0
            processed_frames = unobservable_frames = 0
            trial_seeds = master_rng.integers(0, 2**31 - 1, size=n_trials)
            tasks = [
                (int(s), room_cfg, sim_cfg, swf_cfg, temp_assumed_c, bootstrap_mode)
                for s in trial_seeds
            ]
            results = (
                pool.map(_eval_single_trial, tasks)
                if pool is not None
                else map(_eval_single_trial, tasks)
            )

            for result in results:
                if result.swf is not None:
                    swf_rows.append(result.swf)
                if result.eskf is not None:
                    eskf_rows.append(result.eskf)
                for failure in result.failures:
                    failures[failure] = failures.get(failure, 0) + 1
                all_sigma_innov.extend(result.innov_stds)
                marginalizations += result.marginalizations
                trials_with_marginalization += int(result.marginalizations > 0)
                resets += result.resets
                processed_frames += result.processed_frames
                unobservable_frames += result.unobservable_frames

            sigma_tau_pred = float(np.median(all_sigma_innov)) if all_sigma_innov else sigma_tau_s
            t_gate_gated_s = min(
                t_gate_wide_s,
                2.0 * math.sqrt(swf_cfg.gating_chi2_threshold) * sigma_tau_pred,
            )
            crlb_d_m, zzb_wide_d_m, zzb_gated_d_m = _compute_zzb_bounds(
                snr_lin, beta_rms_hz, c_mps, t_gate_wide_s, t_gate_gated_s
            )
            pt = SnrEvalPoint(
                snr_out_db=float(snr_db),
                n_trials=n_trials,
                sigma_tau_s=sigma_tau_s,
                crlb_d_m=crlb_d_m,
                zzb_d_m=zzb_gated_d_m,
                zzb_wide_d_m=zzb_wide_d_m,
                zzb_gated_d_m=zzb_gated_d_m,
                t_gate_wide_s=t_gate_wide_s,
                t_gate_gated_s=t_gate_gated_s,
                swf=_summarize_trials(swf_rows),
                eskf=_summarize_trials(eskf_rows),
                swf_successes=len(swf_rows),
                eskf_successes=len(eskf_rows),
                failures=failures,
                swf_marginalizations=marginalizations,
                swf_trials_with_marginalization=trials_with_marginalization,
                swf_resets=resets,
                swf_processed_frames=processed_frames,
                swf_unobservable_frames=unobservable_frames,
            )
            points.append(pt)
            print(
                f"[swf_eval] SNR={snr_db:5.1f} dB done: "
                f"SWF success={pt.swf_successes}/{n_trials}, marginalizations={marginalizations} "
                f"| ESKF success={pt.eskf_successes}/{n_trials}",
                file=sys.stderr,
                flush=True,
            )

    return MonteCarloEvalReport(
        git_sha=_git_sha(),
        seed=int(seed),
        python_version=platform.python_version(),
        numpy_version=np.__version__,
        scipy_version=scipy.__version__,
        beta_rms_hz=beta_rms_hz,
        temperature_known=temperature_known,
        config={
            "snr_db_list": list(snr_db_list),
            "n_trials": n_trials,
            "duration_s": duration_s,
            "keyframe_rate_hz": keyframe_rate_hz,
            "num_visual_points": num_visual_points,
            "lm_max_iters": lm_max_iters,
            "bootstrap_mode": bootstrap_mode,
            "clock_offset_s": clock_offset_s,
            "startup_static_s": startup_s,
            "workers": eff_workers,
            "config_by_snr": config_by_snr,
            "room": _to_jsonable(room_cfg),
            "t_gate_wide_s": t_gate_wide_s,
            "c_mps": c_mps,
            "room_bounds_m": {
                "x": [room_cfg.x_min_m, room_cfg.x_max_m],
                "y": [room_cfg.y_min_m, room_cfg.y_max_m],
                "z": [room_cfg.z_min_m, room_cfg.z_max_m],
            },
        },
        points=tuple(points),
    )


def format_markdown_table(report: MonteCarloEvalReport) -> str:
    """Report successful-trial metrics without disguising failed/undersized sweeps."""

    def cells(metrics: EstimatorMetrics | None, completed: int, n: int) -> str:
        if metrics is None:
            return f"N/A | N/A | FAIL ({completed}/{n})"
        status = (
            "FAIL"
            if completed != n or not metrics.in_nees_95_bounds
            else ("PASS" if n >= 100 else "BLOCKED (<100 trials)")
        )
        return (
            f"{metrics.rmse_d_m * 1e3:.2f} | {metrics.nees_mean:.3f} | {status} ({completed}/{n})"
        )

    lines = [
        "| SNR (dB) | CRLB (mm) | ZZB gated (mm) | ZZB wide (mm) "
        "| SWF RMSE (mm) | SWF NEES | SWF NEES gate | ESKF RMSE (mm) "
        "| ESKF NEES | ESKF NEES gate | SWF margins |",
        "| ---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | ---: | :---: | ---: |",
    ]
    for pt in report.points:
        lines.append(
            f"| {pt.snr_out_db:.1f} | {pt.crlb_d_m * 1e3:.2f} | {pt.zzb_gated_d_m * 1e3:.2f} "
            f"| {pt.zzb_wide_d_m * 1e3:.2f} | {cells(pt.swf, pt.swf_successes, pt.n_trials)} "
            f"| {cells(pt.eskf, pt.eskf_successes, pt.n_trials)} | {pt.swf_marginalizations} |"
        )
    return "\n".join(lines)


def _report_to_jsonable(report: MonteCarloEvalReport) -> dict[str, Any]:
    return {
        "git_sha": report.git_sha,
        "seed": report.seed,
        "python_version": report.python_version,
        "numpy_version": report.numpy_version,
        "scipy_version": report.scipy_version,
        "beta_rms_hz": report.beta_rms_hz,
        "temperature_known": report.temperature_known,
        "config": report.config,
        "points": [asdict(pt) for pt in report.points],
    }


def _reference_constants() -> tuple[float, float, float]:
    """Return (beta_rms_hz, c_mps, t_gate_wide_s) for default Hann chirp and Sonar range."""
    chirp_cfg = ChirpConfig()
    dsp_cfg = SonarDspConfig(chirp=chirp_cfg)
    beta_rms_hz = spectral_rms_bandwidth_hz(
        generate_up_chirp(chirp_cfg), float(chirp_cfg.sample_rate_hz)
    )
    c_mps = speed_of_sound_mps(dsp_cfg.temperature_c)
    t_gate_wide_s = 2.0 * (dsp_cfg.max_wall_distance_m - dsp_cfg.min_wall_distance_m) / c_mps
    return beta_rms_hz, c_mps, t_gate_wide_s


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Module C Monte-Carlo NEES/CRLB/ZZB eval.")
    parser.add_argument("--trials", type=int, default=DEFAULT_N_TRIALS)
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED)
    parser.add_argument("--unknown-temp", action="store_true")
    parser.add_argument("--duration", type=float, default=DEFAULT_DURATION_S)
    parser.add_argument("--snr", type=float, nargs="+", default=DEFAULT_SNR_DB_LIST)
    parser.add_argument("--bootstrap", choices=("sensor", "oracle"), default="sensor")
    parser.add_argument("--clock-offset", type=float, default=DEFAULT_CLOCK_OFFSET_S)
    parser.add_argument("--workers", type=int, default=None)
    parser.add_argument("--out-json", type=Path, default=None)
    args = parser.parse_args()

    report = run_monte_carlo_snr_eval(
        n_trials=args.trials,
        seed=args.seed,
        temperature_known=not args.unknown_temp,
        max_workers=args.workers,
        duration_s=args.duration,
        snr_db_list=tuple(args.snr),
        bootstrap_mode=args.bootstrap,
        clock_offset_s=args.clock_offset,
    )
    print(format_markdown_table(report))
    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(
            json.dumps(_report_to_jsonable(report), indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        print(f"\nWrote evaluation JSON to {args.out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
