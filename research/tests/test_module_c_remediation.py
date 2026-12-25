"""Regression coverage for ingress atomicity and observational Monte Carlo."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest

from dista_research.so3 import s2_tangent_basis
from dista_research.swf_backend import SwfBackend
from dista_research.swf_config import KeyframeInput, PlaneState, PoseState, SwfConfig
from dista_research.swf_eval import _bootstrap, _frame_to_keyframes, run_monte_carlo_snr_eval
from dista_research.swf_sim import SimScenarioConfig, simulate_swf_sequence


def _backend() -> SwfBackend:
    be = SwfBackend(SwfConfig(window_size=3, r_bc=np.eye(3)))
    n = np.array([0.0, 0.0, 1.0])
    st = PoseState(np.eye(3), np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3))
    be.initialize_static(st, PlaneState(n, s2_tangent_basis(n), 2.0), t_ns=100, frame_id=10)
    return be


def _frame(fid: int, ns: int) -> KeyframeInput:
    return KeyframeInput(fid, ns, True, None, (), None, np.zeros(3))


@pytest.mark.parametrize(("fid", "ns"), [(10, 200), (9, 200), (11, 100), (11, 99), (11, -1)])
def test_ingress_rejects_invalid_order_and_preserves_state(fid: int, ns: int) -> None:
    be = _backend()
    before = be.last_estimate
    cov = be.last_covariance
    with pytest.raises(ValueError, match="strictly increasing"):
        be.process_keyframe(_frame(fid, ns))
    assert be.frame_ids == (10,)
    assert be.last_estimate is before
    np.testing.assert_array_equal(be.last_covariance, cov)
    assert be.process_keyframe(_frame(11, 200)).window_len == 2


def test_reject_reused_id_after_marginalization() -> None:
    be = _backend()
    for fid in range(11, 15):
        be.process_keyframe(_frame(fid, 100 * (fid - 9)))
    assert 10 not in be.frame_ids
    with pytest.raises(ValueError, match="strictly increasing"):
        be.process_keyframe(_frame(10, 800))
    assert be.process_keyframe(_frame(15, 900)).window_len == 3


def test_solver_failure_after_mutation_rolls_back_and_retries(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    be = _backend()
    control = _backend()
    for fid in (11, 12, 13):
        be.process_keyframe(_frame(fid, 100 * (fid - 9)))
        control.process_keyframe(_frame(fid, 100 * (fid - 9)))
    old_ids = be.frame_ids
    old_cov = be.last_covariance
    old_prior = be.prior
    old_state = be.last_estimate
    old_fej = be.fej_states
    assert old_prior is not None and old_state is not None
    original = SwfBackend._marginalize_old

    def fail_after_margin(self: SwfBackend) -> None:
        original(self)
        raise np.linalg.LinAlgError("injected post-marginalization failure")

    with monkeypatch.context() as mp:
        mp.setattr(SwfBackend, "_marginalize_old", fail_after_margin)
        with pytest.raises(np.linalg.LinAlgError, match="injected"):
            be.process_keyframe(_frame(14, 600))
    assert be.frame_ids == old_ids
    assert be.last_estimate is not None
    assert be.last_estimate.timestamp_boottime_ns == old_state.timestamp_boottime_ns
    np.testing.assert_array_equal(be.last_covariance, old_cov)
    assert be.prior is not None
    np.testing.assert_array_equal(be.prior.lambda_p, old_prior.lambda_p)
    assert be.fej_states.keys() == old_fej.keys()
    for fid in old_fej:
        np.testing.assert_array_equal(be.fej_states[fid].rotation_wb, old_fej[fid].rotation_wb)
    got = be.process_keyframe(_frame(14, 600))
    expected = control.process_keyframe(_frame(14, 600))
    assert got.d_perp_m == pytest.approx(expected.d_perp_m)
    np.testing.assert_array_equal(be.last_covariance, control.last_covariance)


def test_sensor_bootstrap_does_not_read_truth() -> None:
    cfg = SimScenarioConfig(
        duration_s=1.6,
        startup_static_s=0.4,
        dt_clock_true_s=0.02,
        num_visual_points=8,
        gyro_bias_true_rad_s=np.array([0.02, 0.01, -0.01]),
    )
    seq = simulate_swf_sequence(seed=123, config=cfg)
    estimator = SwfBackend(SwfConfig(r_bc=cfg.r_bc, p_bs_m=cfg.p_bs_m, p_bm_m=cfg.p_bm_m))
    start_idx, init = _bootstrap(estimator, seq, 25.0, "sensor")
    # Corrupt ground truth only, preserve measured samples and observations.
    altered = replace(
        seq,
        frames=tuple(
            replace(
                f,
                gt=replace(
                    f.gt,
                    pose=replace(f.gt.pose, position_w_m=np.full(3, 1000.0)),
                    d_perp_m=999.0,
                    gyro_true_rad_s=np.full(3, 999.0),
                    plane=replace(f.gt.plane, d_m=999.0),
                ),
            )
            for f in seq.frames
        ),
    )
    estimator2 = SwfBackend(estimator.cfg)
    start_idx2, init2 = _bootstrap(estimator2, altered, 25.0, "sensor")
    assert start_idx == start_idx2 == 4
    assert init.dt_clock_s == init2.dt_clock_s == 0.0
    assert init.d_perp_m == init2.d_perp_m
    np.testing.assert_array_equal(init.state.rotation_wb, init2.state.rotation_wb)
    kfs = _frame_to_keyframes(altered, 25.0)
    segment = seq.frames[5].imu_segment
    assert segment is not None
    np.testing.assert_array_equal(kfs[5].gyro_at_kf_rad_s, segment.samples[-1].gyro_rad_s)
    assert kfs[5].imu_preint is not None
    np.testing.assert_array_equal(kfs[5].imu_preint.bg_bar_rad_s, np.zeros(3))


def test_monte_carlo_crosses_window_and_reports_coverage() -> None:
    report = run_monte_carlo_snr_eval(
        snr_db_list=(10.0,), n_trials=1, seed=123, max_workers=1, duration_s=1.6
    )
    p = report.points[0]
    assert report.config["bootstrap_mode"] == "sensor"
    assert p.swf_successes == p.eskf_successes == 1
    assert not p.failures
    assert p.swf_trials_with_marginalization == 1
    assert p.swf_marginalizations >= 1
    assert p.swf is not None and np.isfinite(p.swf.nees_mean)
