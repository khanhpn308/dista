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
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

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
    VisualObservation,
)
from dista_research.swf_sim import (
    SimFrame,
    SimRoomConfig,
    SimScenarioConfig,
    SimSequence,
    simulate_swf_sequence,
)

DEFAULT_SNR_DB_LIST: tuple[float, ...] = (-5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0)
DEFAULT_N_TRIALS: int = 100
DEFAULT_SEED: int = 20261225
DEFAULT_DURATION_S: float = 0.8
DEFAULT_KEYFRAME_RATE_HZ: float = 10.0
DEFAULT_NUM_VISUAL_POINTS: int = 8
DEFAULT_LM_MAX_ITERS: int = 4


def _git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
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
    swf: EstimatorMetrics
    eskf: EstimatorMetrics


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


def _run_eskf_trial(
    seq: SimSequence,
    swf_cfg: SwfConfig,
    temp_assumed_c: float | None,
) -> tuple[float, float, float, float]:
    """Run AdaptiveEskf on one sequence; return (d_est, d_true, sigma_d, normal_angle_deg)."""
    eskf = AdaptiveEskf(EskfConfig(swf=swf_cfg))
    f0 = seq.frames[0]
    plane0 = PlaneState(
        normal_w=f0.gt.plane.normal_w.copy(),
        basis_bn=s2_tangent_basis(f0.gt.plane.normal_w),
        d_m=float(f0.gt.plane.d_m),
    )
    eskf.initialize(
        f0.gt.pose,
        plane0,
        t_ns=round(f0.t_s * 1.0e9),
        init_dt_clock_s=float(seq.config.dt_clock_true_s),
    )
    for frame in seq.frames[1:]:
        eskf.clone_pose()
        if frame.imu_segment is not None:
            eskf.predict_from_preintegration(frame.imu_segment.preintegration)
        vis_obs = _frame_to_visual_obs(frame, seq.config.focal_length_px)
        if vis_obs:
            eskf.update_visual(vis_obs)
        eskf.marginalize_clone()
        pkt = _frame_to_acoustic_packet(frame, temp_assumed_c)
        if pkt is not None and frame.acoustic_dt_ak_s is not None:
            eskf.update_acoustic(pkt, float(frame.acoustic_dt_ak_s), frame.gt.gyro_true_rad_s)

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
                gyro_at_kf_rad_s=frame.gt.gyro_true_rad_s.copy(),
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
) -> tuple[float, float, float, float, list[float]]:
    """Run SwfBackend on one sequence; return metrics and gating innovation stds [s]."""
    swf = SwfBackend(swf_cfg)
    f0 = seq.frames[0]
    plane0 = PlaneState(
        normal_w=f0.gt.plane.normal_w.copy(),
        basis_bn=s2_tangent_basis(f0.gt.plane.normal_w),
        d_m=float(f0.gt.plane.d_m),
    )
    swf.initialize_static(
        f0.gt.pose,
        plane0,
        t_ns=round(f0.t_s * 1.0e9),
        frame_id=int(f0.frame_idx),
        init_dt_clock_s=float(seq.config.dt_clock_true_s),
        normal_prior_sigma_rad=swf_cfg.init_normal_prior_sigma_rad,
        d_prior_sigma_m=0.10,
    )
    kfs = _frame_to_keyframes(seq, temp_assumed_c)
    sigma_innov_list: list[float] = []
    est = swf.last_estimate
    assert est is not None

    for kf in kfs[1:]:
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

    gt_last = seq.frames[-1].gt
    ang_deg = _normal_angle_error_deg(est.plane.normal_w, gt_last.plane.normal_w)
    return (
        float(est.d_perp_m),
        float(gt_last.d_perp_m),
        float(est.sigma_d_m),
        ang_deg,
        sigma_innov_list,
    )


def _init_worker_threads() -> None:
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    os.environ["OMP_NUM_THREADS"] = "1"
    os.environ["MKL_NUM_THREADS"] = "1"


def _eval_single_trial(
    args: tuple[int, SimRoomConfig, SimScenarioConfig, SwfConfig, float | None],
) -> tuple[
    tuple[float, float, float, float],
    tuple[float, float, float, float],
    list[float],
]:
    trial_seed, room_cfg, sim_cfg, swf_cfg, temp_assumed_c = args
    seq = simulate_swf_sequence(seed=trial_seed, room=room_cfg, config=sim_cfg)
    d_swf, d_t_swf, sig_swf, ang_swf, innov_stds = _run_swf_trial(seq, swf_cfg, temp_assumed_c)
    d_eskf, d_t_eskf, sig_eskf, ang_eskf = _run_eskf_trial(seq, swf_cfg, temp_assumed_c)
    return (
        (d_swf - d_t_swf, d_t_swf, sig_swf, ang_swf),
        (d_eskf - d_t_eskf, d_t_eskf, sig_eskf, ang_eskf),
        innov_stds,
    )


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
) -> MonteCarloEvalReport:
    """Run matched Monte-Carlo SNR sweep comparing SwfBackend and AdaptiveEskf."""
    if n_trials < 1:
        raise ValueError("n_trials must be >= 1")
    if not snr_db_list:
        raise ValueError("snr_db_list must be non-empty")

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
    )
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
            sim_cfg = SimScenarioConfig(
                mode="excited",
                duration_s=duration_s,
                keyframe_rate_hz=keyframe_rate_hz,
                snr_out_db=float(snr_db),
                sigma_tau_0_s=sigma_tau_s,
                num_visual_points=num_visual_points,
                lambda_0=swf_cfg.lambda_0,
                temp_true_c=base_sim_cfg.temp_true_c,
                temp_assumed_c=base_sim_cfg.temp_true_c,
                r_bc=base_sim_cfg.r_bc.copy(),
                p_bc_m=base_sim_cfg.p_bc_m.copy(),
                p_bs_m=base_sim_cfg.p_bs_m.copy(),
                p_bm_m=base_sim_cfg.p_bm_m.copy(),
                sigma_px=base_sim_cfg.sigma_px,
                imu_noise=base_sim_cfg.imu_noise,
            )

            swf_err = np.empty(n_trials, dtype=np.float64)
            swf_true = np.empty(n_trials, dtype=np.float64)
            swf_sig = np.empty(n_trials, dtype=np.float64)
            swf_ang = np.empty(n_trials, dtype=np.float64)

            eskf_err = np.empty(n_trials, dtype=np.float64)
            eskf_true = np.empty(n_trials, dtype=np.float64)
            eskf_sig = np.empty(n_trials, dtype=np.float64)
            eskf_ang = np.empty(n_trials, dtype=np.float64)

            all_sigma_innov: list[float] = []
            trial_seeds = master_rng.integers(0, 2**31 - 1, size=n_trials)
            tasks = [(int(s), room_cfg, sim_cfg, swf_cfg, temp_assumed_c) for s in trial_seeds]
            if pool is not None:
                results = list(pool.map(_eval_single_trial, tasks))
            else:
                results = [_eval_single_trial(task) for task in tasks]

            for idx, (swf_r, eskf_r, innov_stds) in enumerate(results):
                swf_err[idx], swf_true[idx], swf_sig[idx], swf_ang[idx] = swf_r
                eskf_err[idx], eskf_true[idx], eskf_sig[idx], eskf_ang[idx] = eskf_r
                all_sigma_innov.extend(innov_stds)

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
                swf=_summarize_metrics(swf_err, swf_true, swf_sig, swf_ang),
                eskf=_summarize_metrics(eskf_err, eskf_true, eskf_sig, eskf_ang),
            )
            points.append(pt)
            print(
                f"[swf_eval] SNR={snr_db:5.1f} dB done: "
                f"SWF rmse={pt.swf.rmse_d_m * 1e3:.2f}mm nees={pt.swf.nees_mean:.3f} "
                f"| ESKF rmse={pt.eskf.rmse_d_m * 1e3:.2f}mm nees={pt.eskf.nees_mean:.3f}",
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
    """Render concise Markdown comparison table for Monte-Carlo NEES/CRLB/ZZB results."""
    lines = [
        "| SNR (dB) | CRLB (mm) | ZZB_gated (mm) | ZZB_wide (mm) "
        "| SWF RMSE (mm) | SWF NEES | SWF 95% | ESKF RMSE (mm) | ESKF NEES | ESKF 95% |",
        "| ---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | ---: | :---: |",
    ]
    for pt in report.points:
        lines.append(
            f"| {pt.snr_out_db:6.1f} "
            f"| {pt.crlb_d_m * 1e3:8.2f} "
            f"| {pt.zzb_gated_d_m * 1e3:12.2f} "
            f"| {pt.zzb_wide_d_m * 1e3:11.2f} "
            f"| {pt.swf.rmse_d_m * 1e3:11.2f} "
            f"| {pt.swf.nees_mean:7.3f} "
            f"| {'PASS' if pt.swf.in_nees_95_bounds else 'FAIL'} "
            f"| {pt.eskf.rmse_d_m * 1e3:12.2f} "
            f"| {pt.eskf.nees_mean:8.3f} "
            f"| {'PASS' if pt.eskf.in_nees_95_bounds else 'FAIL'} |"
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
    parser.add_argument("--workers", type=int, default=None)
    parser.add_argument("--out-json", type=Path, default=None)
    args = parser.parse_args()

    report = run_monte_carlo_snr_eval(
        n_trials=args.trials,
        seed=args.seed,
        temperature_known=not args.unknown_temp,
        max_workers=args.workers,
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
