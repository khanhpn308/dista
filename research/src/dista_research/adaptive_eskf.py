"""Adaptive Error-State EKF (19D + 25D Stochastic Cloning) baseline B4 for Module C.

Implements `docs/module_c_implementation_spec.md` (§2, §5.1, §6, §8, §9.1) under the
canonical room-to-wall Hesse plane convention of
`docs/adr/ADR-002-plane-normal-and-vio-conventions.md` (§1, §2, §3).

Error-state ordering (Decision Log D-05):
- 19D: `[0:3] dphi, [3:6] dp, [6:9] dv, [9:12] dbg, [12:15] dba,
        [15:17] dxi_pi, [17] dd, [18] ddt`
- 25D Stochastic Cloning: `[0:19]` current 19D + `[19:22] dphi_clone, [22:25] dp_clone`.

Sign convention (Decision Log D-07):
- Factor residuals in `swf_acoustic_factor` and `swf_visual_factor` use `r = z - h(X)`,
  so `J = dr/dx = -dh/dx`. With ESKF innovation `e = r`, the measurement matrix is
  strictly `H = -J`.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

from dista_research.imu_preintegration import ImuPreintegrationResult
from dista_research.so3 import (
    exp_so3,
    gauge_invariant_distance_sigma,
    parallel_transport_rotation,
    plane_boxplus,
    right_jacobian_so3,
    skew,
    wall_distance_and_jacobian,
)
from dista_research.swf_acoustic_factor import (
    cauchy_loss_and_weight,
    compute_acoustic_variance_s2,
    evaluate_acoustic_factor,
    huber_loss_and_weight,
)
from dista_research.swf_config import (
    AcousticPacket,
    EskfConfig,
    EskfEstimate,
    Float64Array,
    PlaneState,
    PoseState,
    VisualObservation,
)
from dista_research.swf_visual_factor import (
    compute_visual_covariance_norm,
    evaluate_visual_factor,
)

__all__ = ["AdaptiveEskf"]

_STATE_DIM_19 = 19
_STATE_DIM_25 = 25
_D_PERP_SUB_IDX: tuple[int, ...] = (0, 1, 2, 3, 4, 5, 15, 16, 17)
_ZERO_VEC3 = np.zeros(3, dtype=np.float64)
_MAX_TIMESTAMP_NS = (1 << 63) - 1
# Same relative eigen noise floor as the SWF information eigendecomposition.
_COV_REL_TOL = 1.0e-13


def _covariance_valid(mat: Float64Array, dim: int) -> bool:
    if mat.shape != (dim, dim) or not np.all(np.isfinite(mat)):
        return False
    tol = _COV_REL_TOL * float(np.max(np.abs(mat)))
    if np.max(np.abs(mat - mat.T)) > tol:
        return False
    return bool(np.linalg.eigvalsh(_symmetrize(mat))[0] >= -tol)


def _advanced_timestamp(timestamp_ns: int, dt_s: float) -> int:
    ns = dt_s * 1.0e9
    if not math.isfinite(ns) or ns < 0.0:
        raise ValueError("Invalid timestamp increment")
    # Match C++ round-to-nearest, ties away from zero, without overflowing int64.
    whole = math.floor(ns)
    increment = whole + int(ns - whole >= 0.5)
    if increment > _MAX_TIMESTAMP_NS - timestamp_ns:
        raise ValueError("Timestamp increment would overflow int64")
    return timestamp_ns + increment


def _symmetrize(mat: Float64Array) -> Float64Array:
    out: Float64Array = 0.5 * (mat + mat.T)
    return out


class AdaptiveEskf:
    """Adaptive ESKF with 19D core error state and 25D Stochastic Cloning for vision."""

    def __init__(self, cfg: EskfConfig | None = None) -> None:
        self.cfg: EskfConfig = cfg if cfg is not None else EskfConfig()
        self._initialized: bool = False
        self._timestamp_ns: int = 0

        self._r: Float64Array = np.eye(3, dtype=np.float64)
        self._p_vec: Float64Array = np.zeros(3, dtype=np.float64)
        self._v: Float64Array = np.zeros(3, dtype=np.float64)
        self._bg: Float64Array = np.zeros(3, dtype=np.float64)
        self._ba: Float64Array = np.zeros(3, dtype=np.float64)
        self._plane: PlaneState = PlaneState(
            normal_w=np.array([0.0, 0.0, 1.0], dtype=np.float64),
            basis_bn=np.array([[1.0, 0.0], [0.0, 1.0], [0.0, 0.0]], dtype=np.float64),
            d_m=1.0,
        )
        self._dt_clock_s: float = 0.0

        self._p: Float64Array = np.eye(_STATE_DIM_19, dtype=np.float64)
        self._clone_active: bool = False
        self._r_clone: Float64Array | None = None
        self._p_clone: Float64Array | None = None

        self._last_acoustic_t_ns: int | None = None
        self._last_seen_acoustic_t_ns: int | None = None
        self._last_acoustic_tau_s: float | None = None
        self._last_acoustic_accepted: bool = False
        self._last_visual_inliers: int = 0

    def _require_initialized(self) -> None:
        if not self._initialized:
            raise RuntimeError("AdaptiveEskf must be initialized before use")

    def _current_pose_state(self) -> PoseState:
        return PoseState(
            rotation_wb=self._r.copy(),
            position_w_m=self._p_vec.copy(),
            velocity_w_m_s=self._v.copy(),
            gyro_bias_rad_s=self._bg.copy(),
            acc_bias_m_s2=self._ba.copy(),
        )

    def _build_default_covariance(self) -> Float64Array:
        cov = np.zeros((_STATE_DIM_19, _STATE_DIM_19), dtype=np.float64)
        diag = np.array(
            [
                self.cfg.init_rot_sigma_rad**2,
                self.cfg.init_rot_sigma_rad**2,
                self.cfg.init_rot_sigma_rad**2,
                self.cfg.init_pos_sigma_m**2,
                self.cfg.init_pos_sigma_m**2,
                self.cfg.init_pos_sigma_m**2,
                self.cfg.init_vel_sigma_mps**2,
                self.cfg.init_vel_sigma_mps**2,
                self.cfg.init_vel_sigma_mps**2,
                self.cfg.init_bg_sigma_rad_s**2,
                self.cfg.init_bg_sigma_rad_s**2,
                self.cfg.init_bg_sigma_rad_s**2,
                self.cfg.init_ba_sigma_m_s2**2,
                self.cfg.init_ba_sigma_m_s2**2,
                self.cfg.init_ba_sigma_m_s2**2,
                self.cfg.init_normal_sigma_rad**2,
                self.cfg.init_normal_sigma_rad**2,
                self.cfg.init_d_sigma_m**2,
                self.cfg.init_dt_sigma_s**2,
            ],
            dtype=np.float64,
        )
        np.fill_diagonal(cov, diag)
        return cov

    def _apply_joseph_update_and_reset(
        self,
        h_mat: Float64Array,
        innov: Float64Array,
        r_eff: Float64Array,
    ) -> bool:
        """Apply Joseph-form Kalman update, manifold injection, and G_reset covariance reset."""
        dim = self._p.shape[0]
        p_cur = self._p
        s_mat = h_mat @ p_cur @ h_mat.T + r_eff
        s_mat = _symmetrize(s_mat)
        if not np.all(np.isfinite(s_mat)):
            return False

        try:
            hp = h_mat @ p_cur
            k_mat: Float64Array = np.asarray(np.linalg.solve(s_mat, hp).T, dtype=np.float64)
        except np.linalg.LinAlgError:
            return False

        dx: Float64Array = k_mat @ innov
        if not (np.all(np.isfinite(k_mat)) and np.all(np.isfinite(dx))):
            return False

        eye_dim = np.eye(dim, dtype=np.float64)
        ikh = eye_dim - k_mat @ h_mat
        p_upd = ikh @ p_cur @ ikh.T + k_mat @ r_eff @ k_mat.T
        if not np.all(np.isfinite(p_upd)):
            return False

        dphi = dx[0:3]
        dp = dx[3:6]
        dv = dx[6:9]
        dbg = dx[9:12]
        dba = dx[12:15]
        dxi_pi = dx[15:17]
        dd = float(dx[17])
        ddt = float(dx[18])

        n_old = self._plane.normal_w
        b_old = self._plane.basis_bn
        r_new = self._r @ exp_so3(dphi)
        p_new_vec = self._p_vec + dp
        v_new = self._v + dv
        bg_new = self._bg + dbg
        ba_new = self._ba + dba
        n_new, b_new, d_new = plane_boxplus(n_old, b_old, self._plane.d_m, dxi_pi, dd)
        dt_new = self._dt_clock_s + ddt

        g_reset = np.eye(dim, dtype=np.float64)
        eye3 = np.eye(3, dtype=np.float64)
        g_reset[0:3, 0:3] = eye3 - 0.5 * skew(dphi)
        r_pt = parallel_transport_rotation(n_old, n_new)
        g_reset[15:17, 15:17] = b_new.T @ r_pt @ b_old

        r_clone_new: Float64Array | None = None
        p_clone_new: Float64Array | None = None
        if self._clone_active and dim == _STATE_DIM_25:
            assert self._r_clone is not None and self._p_clone is not None
            dphi_clone = dx[19:22]
            dp_clone = dx[22:25]
            r_clone_new = self._r_clone @ exp_so3(dphi_clone)
            p_clone_new = self._p_clone + dp_clone
            g_reset[19:22, 19:22] = eye3 - 0.5 * skew(dphi_clone)

        p_new = _symmetrize(g_reset @ p_upd @ g_reset.T)
        if not np.all(np.isfinite(p_new)):
            return False

        self._r = r_new
        self._p_vec = p_new_vec
        self._v = v_new
        self._bg = bg_new
        self._ba = ba_new
        self._plane = PlaneState(normal_w=n_new, basis_bn=b_new, d_m=d_new)
        self._dt_clock_s = dt_new
        self._p = p_new
        if r_clone_new is not None and p_clone_new is not None:
            self._r_clone = r_clone_new
            self._p_clone = p_clone_new
        return True

    def initialize(
        self,
        init_state: PoseState,
        init_plane: PlaneState,
        t_ns: int,
        *,
        init_dt_clock_s: float = 0.0,
        cov_19x19: Float64Array | None = None,
    ) -> EskfEstimate:
        """Initialize nominal state, plane, clock offset, and 19x19 error covariance."""
        if not 0 <= t_ns <= _MAX_TIMESTAMP_NS:
            raise ValueError("Initial timestamp must be non-negative int64")
        if not math.isfinite(init_dt_clock_s):
            raise ValueError("init_dt_clock_s must be finite")
        if cov_19x19 is None:
            cov = self._build_default_covariance()
            if not np.all(np.isfinite(cov)):
                raise ValueError("Default covariance must be finite")
        else:
            cov_arr = np.asarray(cov_19x19, dtype=np.float64)
            if not _covariance_valid(cov_arr, _STATE_DIM_19):
                raise ValueError("cov_19x19 must be finite, symmetric and PSD")
            cov = _symmetrize(cov_arr.copy())

        self._r = np.asarray(init_state.rotation_wb, dtype=np.float64).copy()
        self._p_vec = np.asarray(init_state.position_w_m, dtype=np.float64).copy()
        self._v = np.asarray(init_state.velocity_w_m_s, dtype=np.float64).copy()
        self._bg = np.asarray(init_state.gyro_bias_rad_s, dtype=np.float64).copy()
        self._ba = np.asarray(init_state.acc_bias_m_s2, dtype=np.float64).copy()
        self._plane = PlaneState(
            normal_w=np.asarray(init_plane.normal_w, dtype=np.float64).copy(),
            basis_bn=np.asarray(init_plane.basis_bn, dtype=np.float64).copy(),
            d_m=float(init_plane.d_m),
        )
        self._dt_clock_s = float(init_dt_clock_s)
        self._timestamp_ns = int(t_ns)
        self._p = cov

        self._clone_active = False
        self._r_clone = None
        self._p_clone = None
        self._last_acoustic_t_ns = None
        self._last_seen_acoustic_t_ns = None
        self._last_acoustic_tau_s = None
        self._last_acoustic_accepted = False
        self._last_visual_inliers = 0
        self._initialized = True
        return self.current_estimate()

    def predict_from_imu_sample(
        self,
        gyro_rad_s: Float64Array,
        acc_m_s2: Float64Array,
        dt_s: float,
    ) -> None:
        """Propagate nominal state and covariance from a single IMU measurement."""
        self._require_initialized()
        gyro = np.asarray(gyro_rad_s, dtype=np.float64)
        acc = np.asarray(acc_m_s2, dtype=np.float64)
        if gyro.shape != (3,) or acc.shape != (3,):
            raise ValueError("gyro_rad_s and acc_m_s2 must be (3,) vectors")
        if not (np.all(np.isfinite(gyro)) and np.all(np.isfinite(acc))):
            raise ValueError("gyro_rad_s and acc_m_s2 must be finite")
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be finite and positive")

        next_timestamp = _advanced_timestamp(self._timestamp_ns, dt_s)
        imu_cfg = self.cfg.swf.imu
        g_w = imu_cfg.gravity_world_m_s2
        r_old = self._r
        p_old = self._p_vec
        v_old = self._v

        omega_hat = gyro - self._bg
        acc_hat = acc - self._ba
        phi = omega_hat * dt_s
        d_r = exp_so3(phi)
        j_r = right_jacobian_so3(phi)
        dt2 = dt_s * dt_s

        acc_w = r_old @ acc_hat + g_w
        p_new = p_old + v_old * dt_s + 0.5 * acc_w * dt2
        v_new = v_old + acc_w * dt_s
        r_new = r_old @ d_r

        dim = self._p.shape[0]
        eye3 = np.eye(3, dtype=np.float64)
        r_acc_skew = r_old @ skew(acc_hat)

        f_mat = np.eye(dim, dtype=np.float64)
        f_mat[0:3, 0:3] = d_r.T
        f_mat[0:3, 9:12] = -j_r * dt_s
        f_mat[3:6, 0:3] = -0.5 * r_acc_skew * dt2
        f_mat[3:6, 6:9] = eye3 * dt_s
        f_mat[3:6, 12:15] = -0.5 * r_old * dt2
        f_mat[6:9, 0:3] = -r_acc_skew * dt_s
        f_mat[6:9, 12:15] = -r_old * dt_s

        g_mat = np.zeros((_STATE_DIM_19, 13), dtype=np.float64)
        g_mat[0:3, 0:3] = -j_r * dt_s
        g_mat[3:6, 3:6] = -0.5 * r_old * dt2
        g_mat[6:9, 3:6] = -r_old * dt_s
        g_mat[9:12, 6:9] = eye3
        g_mat[12:15, 9:12] = eye3
        g_mat[18, 12] = 1.0

        q_d = np.zeros((13, 13), dtype=np.float64)
        q_d[0:3, 0:3] = ((imu_cfg.sigma_g_rad_s_sqrt_hz**2) / dt_s) * eye3
        q_d[3:6, 3:6] = ((imu_cfg.sigma_a_m_s2_sqrt_hz**2) / dt_s) * eye3
        q_d[6:9, 6:9] = ((imu_cfg.sigma_bg_rad_s2_sqrt_hz**2) * dt_s) * eye3
        q_d[9:12, 9:12] = ((imu_cfg.sigma_ba_m_s3_sqrt_hz**2) * dt_s) * eye3
        q_d[12, 12] = (self.cfg.dt_random_walk_s_sqrt_hz**2) * dt_s

        q_proc = np.zeros((dim, dim), dtype=np.float64)
        q_proc[:_STATE_DIM_19, :_STATE_DIM_19] = g_mat @ q_d @ g_mat.T
        cov_new = _symmetrize(f_mat @ self._p @ f_mat.T + q_proc)
        if not all(np.all(np.isfinite(a)) for a in (p_new, v_new, r_new, cov_new)):
            raise ValueError("Prediction produced non-finite state or covariance")
        self._p, self._p_vec, self._v, self._r = cov_new, p_new, v_new, r_new
        self._timestamp_ns = next_timestamp

    def predict_from_preintegration(self, preint: ImuPreintegrationResult) -> None:
        """Propagate nominal state and covariance from a preintegrated IMU factor."""
        self._require_initialized()
        dt = float(preint.dt_ij_s)
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError("preint.dt_ij_s must be finite and non-negative")
        cov_preint = np.asarray(preint.covariance_15x15, dtype=np.float64)
        if not _covariance_valid(cov_preint, 15):
            raise ValueError("preint covariance must be finite, symmetric and PSD")
        if dt == 0.0:
            return
        next_timestamp = _advanced_timestamp(self._timestamp_ns, dt)

        g_w = self.cfg.swf.imu.gravity_world_m_s2
        r_old = self._r
        p_old = self._p_vec
        v_old = self._v

        dbg = self._bg - preint.bg_bar_rad_s
        dba = self._ba - preint.ba_bar_m_s2
        phi_bg = preint.j_r_bg @ dbg
        d_r_corr = preint.delta_r @ exp_so3(phi_bg)
        d_v_corr = preint.delta_v_m_s + preint.j_v_bg @ dbg + preint.j_v_ba @ dba
        d_p_corr = preint.delta_p_m + preint.j_p_bg @ dbg + preint.j_p_ba @ dba
        dt2 = dt * dt

        r_new = r_old @ d_r_corr
        v_new = v_old + g_w * dt + r_old @ d_v_corr
        p_new = p_old + v_old * dt + 0.5 * g_w * dt2 + r_old @ d_p_corr

        dim = self._p.shape[0]
        eye3 = np.eye(3, dtype=np.float64)

        f_mat = np.eye(dim, dtype=np.float64)
        f_mat[0:3, 0:3] = d_r_corr.T
        f_mat[0:3, 9:12] = right_jacobian_so3(phi_bg) @ preint.j_r_bg

        f_mat[3:6, 0:3] = -r_old @ skew(d_p_corr)
        f_mat[3:6, 6:9] = eye3 * dt
        f_mat[3:6, 9:12] = r_old @ preint.j_p_bg
        f_mat[3:6, 12:15] = r_old @ preint.j_p_ba

        f_mat[6:9, 0:3] = -r_old @ skew(d_v_corr)
        f_mat[6:9, 9:12] = r_old @ preint.j_v_bg
        f_mat[6:9, 12:15] = r_old @ preint.j_v_ba

        # Reorder preint covariance [dphi, dv, dp, dbg, dba] -> ESKF [dphi, dp, dv, dbg, dba].
        g_mat = np.zeros((_STATE_DIM_19, 15), dtype=np.float64)
        g_mat[0:3, 0:3] = eye3
        g_mat[3:6, 6:9] = r_old
        g_mat[6:9, 3:6] = r_old
        g_mat[9:12, 9:12] = eye3
        g_mat[12:15, 12:15] = eye3

        q_proc = np.zeros((dim, dim), dtype=np.float64)
        q_proc[:_STATE_DIM_19, :_STATE_DIM_19] = g_mat @ cov_preint @ g_mat.T
        q_proc[18, 18] += (self.cfg.dt_random_walk_s_sqrt_hz**2) * dt

        cov_new = _symmetrize(f_mat @ self._p @ f_mat.T + q_proc)
        if not all(np.all(np.isfinite(a)) for a in (p_new, v_new, r_new, cov_new)):
            raise ValueError("Prediction produced non-finite state or covariance")
        self._p, self._p_vec, self._v, self._r = cov_new, p_new, v_new, r_new
        self._timestamp_ns = next_timestamp

    def clone_pose(self) -> None:
        """Augment current (R, p) into stochastic clone slot [19:25] with exact cross-cov."""
        self._require_initialized()
        if not self.cfg.enable_stochastic_cloning:
            return
        if self._clone_active:
            self.marginalize_clone()

        p_aug = np.zeros((_STATE_DIM_25, _STATE_DIM_25), dtype=np.float64)
        p_aug[:_STATE_DIM_19, :_STATE_DIM_19] = self._p
        p_aug[:_STATE_DIM_19, _STATE_DIM_19:_STATE_DIM_25] = self._p[:, 0:6]
        p_aug[_STATE_DIM_19:_STATE_DIM_25, :_STATE_DIM_19] = self._p[0:6, :]
        p_aug[_STATE_DIM_19:_STATE_DIM_25, _STATE_DIM_19:_STATE_DIM_25] = self._p[0:6, 0:6]

        self._p = _symmetrize(p_aug)
        self._r_clone = self._r.copy()
        self._p_clone = self._p_vec.copy()
        self._clone_active = True

    def marginalize_clone(self) -> None:
        """Drop clone state rows/cols [19:25] and return covariance to 19x19."""
        if not self._clone_active:
            return
        self._p = _symmetrize(self._p[:_STATE_DIM_19, :_STATE_DIM_19].copy())
        self._r_clone = None
        self._p_clone = None
        self._clone_active = False

    def update_visual(self, observations: Sequence[VisualObservation]) -> int:
        """Stacked 25D Stochastic-Cloning visual update with Huber IRLS and H = -J."""
        self._require_initialized()
        if not self._clone_active or not observations:
            self._last_visual_inliers = 0
            return 0
        assert self._r_clone is not None and self._p_clone is not None

        state_i = PoseState(
            rotation_wb=self._r_clone,
            position_w_m=self._p_clone,
            velocity_w_m_s=_ZERO_VEC3,
            gyro_bias_rad_s=_ZERO_VEC3,
            acc_bias_m_s2=_ZERO_VEC3,
        )
        state_j = self._current_pose_state()
        swf_cfg = self.cfg.swf

        h_rows: list[Float64Array] = []
        e_rows: list[Float64Array] = []
        r_blocks: list[Float64Array] = []

        for obs in observations:
            if obs.lambda_min < swf_cfg.lambda_th:
                continue
            if obs.covariance_2x2 is not None:
                cov = _symmetrize(np.asarray(obs.covariance_2x2, dtype=np.float64))
                if not np.all(np.isfinite(cov)):
                    continue
            else:
                cov_opt = compute_visual_covariance_norm(
                    obs.lambda_min, obs.fx_px, obs.fy_px, swf_cfg
                )
                if cov_opt is None:
                    continue
                cov = cov_opt

            ev = evaluate_visual_factor(
                state_i, state_j, self._plane, obs.u_bar_i, obs.u_bar_j, swf_cfg
            )
            if not ev.valid:
                continue

            # Decision Log D-07: r = z - h(X), so H = -J.
            h_l = np.zeros((2, _STATE_DIM_25), dtype=np.float64)
            h_l[:, 0:3] = -ev.j_phi_j
            h_l[:, 3:6] = -ev.j_p_j
            h_l[:, 15:17] = -ev.j_xi_pi
            h_l[:, 17:18] = -ev.j_d
            h_l[:, 19:22] = -ev.j_phi_i
            h_l[:, 22:25] = -ev.j_p_i

            e_l = ev.residual
            s_l = _symmetrize(h_l @ self._p @ h_l.T + cov)
            if not (
                np.all(np.isfinite(h_l)) and np.all(np.isfinite(e_l)) and np.all(np.isfinite(s_l))
            ):
                continue

            try:
                maha2 = float(e_l @ np.linalg.solve(s_l, e_l))
                sq_norm_meas = float(e_l @ np.linalg.solve(cov, e_l))
            except np.linalg.LinAlgError:
                continue
            if not (math.isfinite(maha2) and math.isfinite(sq_norm_meas)):
                continue
            if maha2 > swf_cfg.gating_chi2_threshold:
                continue

            _, weight_h = huber_loss_and_weight(sq_norm_meas, swf_cfg.huber_delta)
            r_eff_l = cov / weight_h
            if not np.all(np.isfinite(r_eff_l)):
                continue

            h_rows.append(h_l)
            e_rows.append(e_l)
            r_blocks.append(r_eff_l)

        num_inliers = len(h_rows)
        if num_inliers == 0:
            self._last_visual_inliers = 0
            return 0

        h_stack = np.vstack(h_rows)
        e_stack = np.concatenate(e_rows)
        r_stack = np.zeros((2 * num_inliers, 2 * num_inliers), dtype=np.float64)
        for idx, block in enumerate(r_blocks):
            sl = slice(2 * idx, 2 * idx + 2)
            r_stack[sl, sl] = block

        updated = self._apply_joseph_update_and_reset(h_stack, e_stack, r_stack)
        self._last_visual_inliers = num_inliers if updated else 0
        return self._last_visual_inliers

    def update_acoustic(
        self,
        packet: AcousticPacket,
        dt_ak_s: float,
        gyro_meas_rad_s: Float64Array,
    ) -> bool:
        """Motion-guided gated acoustic update with Cauchy IRLS and H = -J."""
        self._require_initialized()
        gyro = np.asarray(gyro_meas_rad_s, dtype=np.float64)
        if gyro.shape != (3,) or not np.all(np.isfinite(gyro)):
            raise ValueError("gyro_meas_rad_s must be a finite (3,) vector")
        if (
            not 0 <= packet.timestamp_boottime_ns <= _MAX_TIMESTAMP_NS
            or (
                self._last_seen_acoustic_t_ns is not None
                and packet.timestamp_boottime_ns <= self._last_seen_acoustic_t_ns
            )
        ):
            self._last_acoustic_accepted = False
            return False
        self._last_seen_acoustic_t_ns = packet.timestamp_boottime_ns
        if not packet.is_unclipped or not packet.candidates or not math.isfinite(dt_ak_s):
            self._last_acoustic_accepted = False
            return False

        swf_cfg = self.cfg.swf
        state_k = self._current_pose_state()
        dim = self._p.shape[0]
        v_r_pred = float(np.dot(self._plane.normal_w, self._v))
        can_check_sign = (
            abs(v_r_pred) > swf_cfg.v_sign_deadzone_mps
            and self._last_acoustic_t_ns is not None
            and self._last_acoustic_tau_s is not None
            and packet.timestamp_boottime_ns > self._last_acoustic_t_ns
        )

        best_nll = math.inf
        best_h: Float64Array | None = None
        best_r: float = 0.0
        best_var_s2: float = 0.0
        best_tau_s: float = 0.0

        for cand in packet.candidates:
            var_s2 = compute_acoustic_variance_s2(
                cand.tau_echo_s,
                cand.psr,
                packet.is_unclipped,
                packet.temperature_c,
                swf_cfg,
            )
            if not math.isfinite(var_s2) or var_s2 <= 0.0:
                continue

            if abs(cand.radial_vel_mps - v_r_pred) > swf_cfg.v_doppler_gate_mps:
                continue

            if can_check_sign:
                assert self._last_acoustic_tau_s is not None
                delta_tau = cand.tau_echo_s - self._last_acoustic_tau_s
                if delta_tau != 0.0 and delta_tau * (-v_r_pred) < 0.0:
                    continue

            ev = evaluate_acoustic_factor(
                state_k,
                self._plane,
                self._dt_clock_s,
                cand.tau_echo_s,
                dt_ak_s,
                gyro,
                packet.temperature_c,
                swf_cfg,
            )
            if not ev.valid:
                continue

            # Decision Log D-07: r = z - h(X), so H = -J.
            h_row = np.zeros((1, dim), dtype=np.float64)
            h_row[0, 0:3] = -ev.j_phi_k[0]
            h_row[0, 3:6] = -ev.j_p_k[0]
            h_row[0, 6:9] = -ev.j_v_k[0]
            h_row[0, 9:12] = -ev.j_bg_k[0]
            h_row[0, 15:17] = -ev.j_xi_pi[0]
            h_row[0, 17] = -float(ev.j_d[0, 0])
            h_row[0, 18] = -float(ev.j_dt[0, 0])

            s_innov = float((h_row @ self._p @ h_row.T)[0, 0] + var_s2)
            if not math.isfinite(s_innov) or s_innov <= 0.0:
                continue

            maha2 = (ev.residual * ev.residual) / s_innov
            if not math.isfinite(maha2) or maha2 > swf_cfg.gating_chi2_threshold:
                continue

            nll = 0.5 * math.log(s_innov) + 0.5 * maha2
            if nll < best_nll:
                best_nll = nll
                best_h = h_row
                best_r = ev.residual
                best_var_s2 = var_s2
                best_tau_s = cand.tau_echo_s

        if best_h is None:
            self._last_acoustic_accepted = False
            return False

        sq_norm_meas = (best_r * best_r) / best_var_s2
        _, weight_c = cauchy_loss_and_weight(sq_norm_meas, swf_cfg.cauchy_delta)
        r_eff = np.array([[best_var_s2 / weight_c]], dtype=np.float64)
        innov = np.array([best_r], dtype=np.float64)

        accepted = self._apply_joseph_update_and_reset(best_h, innov, r_eff)
        self._last_acoustic_accepted = accepted
        if accepted:
            self._last_acoustic_t_ns = int(packet.timestamp_boottime_ns)
            self._last_acoustic_tau_s = float(best_tau_s)
        return accepted

    def current_estimate(self) -> EskfEstimate:
        """Return the current state estimate and gauge-invariant wall distance uncertainty."""
        self._require_initialized()
        p19 = self._p[:_STATE_DIM_19, :_STATE_DIM_19].copy()
        p_sub = p19[np.ix_(_D_PERP_SUB_IDX, _D_PERP_SUB_IDX)]
        d_perp_m, j_d_perp = wall_distance_and_jacobian(
            self._r,
            self._p_vec,
            self.cfg.swf.p_bc_m,
            self._plane.normal_w,
            self._plane.basis_bn,
            self._plane.d_m,
        )
        sigma_d_m = gauge_invariant_distance_sigma(j_d_perp, p_sub)
        plane_copy = PlaneState(
            normal_w=self._plane.normal_w.copy(),
            basis_bn=self._plane.basis_bn.copy(),
            d_m=float(self._plane.d_m),
        )
        return EskfEstimate(
            initialized=True,
            timestamp_boottime_ns=self._timestamp_ns,
            state=self._current_pose_state(),
            plane=plane_copy,
            dt_clock_s=float(self._dt_clock_s),
            d_perp_m=d_perp_m,
            sigma_d_m=sigma_d_m,
            covariance_19x19=p19,
            acoustic_accepted=self._last_acoustic_accepted,
            visual_inliers=self._last_visual_inliers,
            clone_active=self._clone_active,
        )
