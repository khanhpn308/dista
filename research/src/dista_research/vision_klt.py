"""Pyramid, Shi-Tomasi grid bucketing, zero-mean IC-KLT, Structure Tensor, and flow expansion."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from dista_research.vio_config import KltConfig, StructureTensorConfig

Float32Array = NDArray[np.float32]
Float64Array = NDArray[np.float64]
BoolArray = NDArray[np.bool_]
Int64Array = NDArray[np.int64]


@dataclass(frozen=True)
class FeatureTrack:
    """Tracked 2D feature at level 0 with monotonic track ID and Structure Tensor score."""

    track_id: int
    u_px: float
    v_px: float
    lambda_min: float


@dataclass(frozen=True)
class KltTrackResult:
    """Output of pyramidal zero-mean IC-KLT with optional Forward-Backward consistency."""

    pts_j_px: Float32Array
    valid_mask: BoolArray
    fb_error_px: Float32Array
    lambda_min: Float32Array


@dataclass(frozen=True)
class FlowExpansionResult:
    """Gyro-derotated translational optical flow and radial expansion rate (ADR-002 §3)."""

    alpha_x_s_inv: float
    alpha_y_s_inv: float
    alpha_z_s_inv: float
    expansion_rate_s_inv: float
    z_dot_over_z_s_inv: float
    residual_flow_s_inv: Float64Array
    derotated_disp_norm: Float64Array
    valid: bool
    num_tracks: int


def _to_float32_luma(image: NDArray[np.uint8] | Float32Array | Float64Array) -> Float32Array:
    arr = np.asarray(image, dtype=np.float32)
    if arr.ndim != 2:
        raise ValueError("image must be a 2D grayscale luma array")
    if not np.all(np.isfinite(arr)):
        raise ValueError("image must contain only finite values")
    return arr


def _blur_5tap_replicate(image: Float32Array) -> Float32Array:
    """Separable 5-tap Gaussian [1, 4, 6, 4, 1]/16 horizontal then vertical, replicate border."""
    h, w = image.shape
    padded_h = np.pad(image, ((0, 0), (2, 2)), mode="edge")
    horiz = (
        padded_h[:, 0:w]
        + np.float32(4.0) * padded_h[:, 1 : w + 1]
        + np.float32(6.0) * padded_h[:, 2 : w + 2]
        + np.float32(4.0) * padded_h[:, 3 : w + 3]
        + padded_h[:, 4 : w + 4]
    ) * np.float32(1.0 / 16.0)

    padded_v = np.pad(horiz, ((2, 2), (0, 0)), mode="edge")
    vert = (
        padded_v[0:h, :]
        + np.float32(4.0) * padded_v[1 : h + 1, :]
        + np.float32(6.0) * padded_v[2 : h + 2, :]
        + np.float32(4.0) * padded_v[3 : h + 3, :]
        + padded_v[4 : h + 4, :]
    ) * np.float32(1.0 / 16.0)
    return np.ascontiguousarray(vert, dtype=np.float32)


def build_image_pyramid(
    image: NDArray[np.uint8] | Float32Array | Float64Array,
    num_levels: int = 3,
) -> list[Float32Array]:
    """Build float32 [0, 255] image pyramid with 5-tap Gaussian and 2x even decimation."""
    if num_levels <= 0:
        raise ValueError("num_levels must be positive")
    level0 = _to_float32_luma(image)
    pyr: list[Float32Array] = [level0]
    for _ in range(1, num_levels):
        blurred = _blur_5tap_replicate(pyr[-1])
        decimated = np.ascontiguousarray(blurred[0::2, 0::2], dtype=np.float32)
        pyr.append(decimated)
    return pyr


def compute_gradients(image: Float32Array) -> tuple[Float32Array, Float32Array]:
    """Central-difference gradients Ix, Iy with replicate clamping (Spec §3.1)."""
    if image.ndim != 2:
        raise ValueError("image must be 2D")
    h, w = image.shape
    pad_x = np.pad(image, ((0, 0), (1, 1)), mode="edge")
    pad_y = np.pad(image, ((1, 1), (0, 0)), mode="edge")
    ix = np.float32(0.5) * (pad_x[:, 2 : w + 2] - pad_x[:, 0:w])
    iy = np.float32(0.5) * (pad_y[2 : h + 2, :] - pad_y[0:h, :])
    return np.ascontiguousarray(ix, dtype=np.float32), np.ascontiguousarray(iy, dtype=np.float32)


def sample_bilinear(image: Float32Array, x: float, y: float) -> float:
    """Bilinear sample of float32 2D array at (x=col, y=row) with edge clamping."""
    h, w = image.shape
    xc = min(max(x, 0.0), float(w - 1))
    yc = min(max(y, 0.0), float(h - 1))
    x0 = math.floor(xc)
    y0 = math.floor(yc)
    x1 = min(x0 + 1, w - 1)
    y1 = min(y0 + 1, h - 1)
    fx = xc - float(x0)
    fy = yc - float(y0)
    v00 = float(image[y0, x0])
    v10 = float(image[y0, x1])
    v01 = float(image[y1, x0])
    v11 = float(image[y1, x1])
    top = v00 + fx * (v10 - v00)
    bot = v01 + fx * (v11 - v01)
    return top + fy * (bot - top)


def _sample_patch_bilinear(
    image: Float32Array,
    cx: float,
    cy: float,
    radius: int,
) -> Float32Array:
    """Vectorized bilinear sampling of a (2r+1)x(2r+1) patch centered at (cx, cy)."""
    h, w = image.shape
    offs = np.arange(-radius, radius + 1, dtype=np.float32)
    xs = np.clip(np.float32(cx) + offs, np.float32(0.0), np.float32(w - 1))
    ys = np.clip(np.float32(cy) + offs, np.float32(0.0), np.float32(h - 1))
    x0 = np.floor(xs).astype(np.int32)
    y0 = np.floor(ys).astype(np.int32)
    x1 = np.minimum(x0 + 1, w - 1)
    y1 = np.minimum(y0 + 1, h - 1)
    fx = (xs - x0.astype(np.float32))[None, :]
    fy = (ys - y0.astype(np.float32))[:, None]

    v00 = image[np.ix_(y0, x0)]
    v10 = image[np.ix_(y0, x1)]
    v01 = image[np.ix_(y1, x0)]
    v11 = image[np.ix_(y1, x1)]
    top = v00 + fx * (v10 - v00)
    bot = v01 + fx * (v11 - v01)
    patch: Float32Array = (top + fy * (bot - top)).astype(np.float32, copy=False)
    return patch


def _lambda_min_2x2(m_xx: float, m_xy: float, m_yy: float) -> float:
    disc = math.hypot(m_xx - m_yy, 2.0 * m_xy)
    return 0.5 * (m_xx + m_yy - disc)


def compute_structure_tensor(
    ix: Float32Array,
    iy: Float32Array,
    u: float,
    v: float,
    radius: int = 7,
) -> tuple[Float32Array, float]:
    """Compute 2x2 Structure Tensor M and lambda_min over (2r+1)x(2r+1) window (Spec §3.4)."""
    gx = _sample_patch_bilinear(ix, u, v, radius)
    gy = _sample_patch_bilinear(iy, u, v, radius)
    m_xx = float(np.sum(gx * gx, dtype=np.float32))
    m_xy = float(np.sum(gx * gy, dtype=np.float32))
    m_yy = float(np.sum(gy * gy, dtype=np.float32))
    mat = np.array([[m_xx, m_xy], [m_xy, m_yy]], dtype=np.float32)
    return mat, _lambda_min_2x2(m_xx, m_xy, m_yy)


def compute_structure_tensor_map(
    ix: Float32Array,
    iy: Float32Array,
    radius: int = 7,
) -> Float32Array:
    """Box-sum lambda_min(M) at every integer pixel using integral images (O(HW))."""
    h, w = ix.shape
    side = 2 * radius + 1
    out = np.zeros((h, w), dtype=np.float32)
    if h < side or w < side:
        return out

    def _box_sum(arr: Float32Array) -> Float64Array:
        integral = np.zeros((h + 1, w + 1), dtype=np.float64)
        integral[1:, 1:] = np.cumsum(np.cumsum(arr.astype(np.float64), axis=0), axis=1)
        box: Float64Array = (
            integral[side : h + 1, side : w + 1]
            - integral[0 : h - side + 1, side : w + 1]
            - integral[side : h + 1, 0 : w - side + 1]
            + integral[0 : h - side + 1, 0 : w - side + 1]
        )
        return box

    m_xx = _box_sum(ix * ix)
    m_xy = _box_sum(ix * iy)
    m_yy = _box_sum(iy * iy)
    disc = np.sqrt((m_xx - m_yy) ** 2 + 4.0 * m_xy * m_xy)
    lmin = 0.5 * (m_xx + m_yy - disc)
    out[radius : h - radius, radius : w - radius] = lmin.astype(np.float32)
    return out


def compute_visual_covariance(
    lambda_min: float,
    fx_px: float,
    fy_px: float,
    cfg: StructureTensorConfig,
) -> Float64Array | None:
    """Texture-scaled visual covariance in normalized coordinates (ADR-002 §2).

    Returns None when lambda_min < lambda_th (point rejected; contributes I_vis = 0).
    """
    if not (math.isfinite(lambda_min) and math.isfinite(fx_px) and math.isfinite(fy_px)):
        return None
    if fx_px <= 0.0 or fy_px <= 0.0:
        raise ValueError("fx_px and fy_px must be positive")
    if lambda_min < cfg.lambda_th:
        return None
    scale = 1.0 + cfg.lambda_0 / lambda_min
    var_x = scale * (cfg.sigma_px * cfg.sigma_px) / (fx_px * fx_px)
    var_y = scale * (cfg.sigma_px * cfg.sigma_px) / (fy_px * fy_px)
    return np.diag(np.array([var_x, var_y], dtype=np.float64))


def detect_features_shi_tomasi_grid(
    pyr_level0: Float32Array,
    existing_pts: list[FeatureTrack] | None,
    cfg: KltConfig,
    next_track_id: int = 1,
) -> tuple[list[FeatureTrack], int]:
    """Detect Shi-Tomasi features with 8x6 grid bucketing and min-distance exclusion (Spec §3.1)."""
    h, w = pyr_level0.shape
    existing = list(existing_pts) if existing_pts is not None else []
    if len(existing) >= cfg.max_features:
        return existing, next_track_id

    margin = max(cfg.border_margin_px, cfg.window_radius_px + 1)
    if w <= 2 * margin or h <= 2 * margin:
        return existing, next_track_id

    ix, iy = compute_gradients(pyr_level0)
    lmin_map = compute_structure_tensor_map(ix, iy, radius=cfg.window_radius_px)

    num_cells = cfg.grid_rows * cfg.grid_cols
    max_per_cell = math.ceil(cfg.max_features / num_cells) + 1
    cell_w = float(w) / float(cfg.grid_cols)
    cell_h = float(h) / float(cfg.grid_rows)
    min_dist2 = float(cfg.min_feature_dist_px * cfg.min_feature_dist_px)

    selected_coords: list[tuple[float, float]] = [(ft.u_px, ft.v_px) for ft in existing]
    cell_counts = [0] * num_cells
    for ft in existing:
        cx = min(max(int(ft.u_px / cell_w), 0), cfg.grid_cols - 1)
        cy = min(max(int(ft.v_px / cell_h), 0), cfg.grid_rows - 1)
        cell_counts[cy * cfg.grid_cols + cx] += 1

    # Gather integer-pixel local candidates exceeding lambda_th inside border margin.
    roi = lmin_map[margin : h - margin, margin : w - margin]
    ys_rel, xs_rel = np.nonzero(roi >= np.float32(cfg.structure_tensor.lambda_th))
    if xs_rel.size == 0:
        return existing, next_track_id

    scores = roi[ys_rel, xs_rel]
    order = np.argsort(-scores, kind="stable")

    tracks = list(existing)
    track_id = next_track_id
    for idx in order:
        if len(tracks) >= cfg.max_features:
            break
        u = float(int(xs_rel[idx]) + margin)
        v = float(int(ys_rel[idx]) + margin)
        cx = min(max(int(u / cell_w), 0), cfg.grid_cols - 1)
        cy = min(max(int(v / cell_h), 0), cfg.grid_rows - 1)
        cell_id = cy * cfg.grid_cols + cx
        if cell_counts[cell_id] >= max_per_cell:
            continue
        too_close = False
        for su, sv in selected_coords:
            du = u - su
            dv = v - sv
            if du * du + dv * dv < min_dist2:
                too_close = True
                break
        if too_close:
            continue
        tracks.append(
            FeatureTrack(
                track_id=track_id,
                u_px=u,
                v_px=v,
                lambda_min=float(scores[idx]),
            )
        )
        selected_coords.append((u, v))
        cell_counts[cell_id] += 1
        track_id += 1

    return tracks, track_id


def _is_inside_safe_border(x: float, y: float, w: int, h: int, radius: int) -> bool:
    lo = float(radius + 1)
    hi_x = float(w - 2 - radius)
    hi_y = float(h - 2 - radius)
    return lo <= x <= hi_x and lo <= y <= hi_y


def _track_single_direction(
    pyr_src: list[Float32Array],
    grads_src: list[tuple[Float32Array, Float32Array]],
    pyr_dst: list[Float32Array],
    pts_src: Float32Array,
    init_pts_dst: Float32Array,
    cfg: KltConfig,
) -> tuple[Float32Array, BoolArray, Float32Array]:
    """Run coarse-to-fine zero-mean 2-DoF IC-KLT from src pyramid to dst pyramid."""
    n_pts = pts_src.shape[0]
    num_levels = len(pyr_src)
    radius = cfg.window_radius_px
    eps = cfg.convergence_eps_px
    lambda_th_0 = cfg.structure_tensor.lambda_th

    out_pts = init_pts_dst.astype(np.float32, copy=True)
    valid = np.ones(n_pts, dtype=bool)
    lmin_l0 = np.zeros(n_pts, dtype=np.float32)

    for idx in range(n_pts):
        u0 = float(pts_src[idx, 0])
        v0 = float(pts_src[idx, 1])
        uj = float(init_pts_dst[idx, 0])
        vj = float(init_pts_dst[idx, 1])
        if not (
            math.isfinite(u0) and math.isfinite(v0) and math.isfinite(uj) and math.isfinite(vj)
        ):
            valid[idx] = False
            continue

        # Track from coarsest level L = num_levels - 1 down to 0.
        ok = True
        for lvl in range(num_levels - 1, -1, -1):
            scale = float(1 << lvl)
            inv_scale = 1.0 / scale
            src_img = pyr_src[lvl]
            dst_img = pyr_dst[lvl]
            ix_img, iy_img = grads_src[lvl]
            h_l, w_l = src_img.shape

            ul = u0 * inv_scale
            vl = v0 * inv_scale
            ql_x = uj * inv_scale - ul
            ql_y = vj * inv_scale - vl

            if not _is_inside_safe_border(ul, vl, w_l, h_l, radius):
                ok = False
                break

            t_patch = _sample_patch_bilinear(src_img, ul, vl, radius)
            gx_patch = _sample_patch_bilinear(ix_img, ul, vl, radius)
            gy_patch = _sample_patch_bilinear(iy_img, ul, vl, radius)
            t_zm = t_patch - np.mean(t_patch, dtype=np.float32)
            s_t = math.sqrt(float(np.mean(t_zm * t_zm, dtype=np.float32)))

            h_xx = float(np.sum(gx_patch * gx_patch, dtype=np.float32))
            h_xy = float(np.sum(gx_patch * gy_patch, dtype=np.float32))
            h_yy = float(np.sum(gy_patch * gy_patch, dtype=np.float32))
            lmin = _lambda_min_2x2(h_xx, h_xy, h_yy)
            if lvl == 0:
                lmin_l0[idx] = np.float32(lmin)
            lambda_th_lvl = lambda_th_0 * (0.25**lvl)
            det = h_xx * h_yy - h_xy * h_xy
            if s_t < 1e-3 or lmin < lambda_th_lvl or det <= 1e-12:
                ok = False
                break

            inv_det = 1.0 / det
            for _ in range(cfg.max_iters_per_level):
                px = ul + ql_x
                py = vl + ql_y
                if not _is_inside_safe_border(px, py, w_l, h_l, radius):
                    ok = False
                    break
                i_patch = _sample_patch_bilinear(dst_img, px, py, radius)
                i_zm = i_patch - np.mean(i_patch, dtype=np.float32)
                s_i = math.sqrt(float(np.mean(i_zm * i_zm, dtype=np.float32)))
                if s_i < 1e-3 or not math.isfinite(s_i):
                    ok = False
                    break
                gamma = np.float32(s_t / s_i)
                err = gamma * i_zm - t_zm
                bx = float(np.sum(gx_patch * err, dtype=np.float32))
                by = float(np.sum(gy_patch * err, dtype=np.float32))
                dq_x = (h_yy * bx - h_xy * by) * inv_det
                dq_y = (-h_xy * bx + h_xx * by) * inv_det
                if not (math.isfinite(dq_x) and math.isfinite(dq_y)):
                    ok = False
                    break
                ql_x -= dq_x
                ql_y -= dq_y
                if math.hypot(dq_x, dq_y) < eps:
                    break

            if not ok:
                break
            final_px = ul + ql_x
            final_py = vl + ql_y
            if not _is_inside_safe_border(final_px, final_py, w_l, h_l, radius):
                ok = False
                break
            uj = final_px * scale
            vj = final_py * scale

        valid[idx] = ok
        out_pts[idx, 0] = np.float32(uj)
        out_pts[idx, 1] = np.float32(vj)

    return out_pts, valid, lmin_l0


def track_ic_klt_pyramid(
    pyr_i: list[Float32Array],
    pyr_j: list[Float32Array],
    pts_i: Float32Array | Float64Array,
    cfg: KltConfig,
    init_pts_j: Float32Array | Float64Array | None = None,
    run_fb_check: bool = True,
) -> KltTrackResult:
    """Track points from pyr_i to pyr_j with zero-mean 15x15 IC-KLT and FB check (Spec §3.1)."""
    if len(pyr_i) != len(pyr_j) or len(pyr_i) == 0:
        raise ValueError("pyr_i and pyr_j must be non-empty pyramids of equal depth")
    pts_src = np.asarray(pts_i, dtype=np.float32)
    if pts_src.ndim != 2 or pts_src.shape[1] != 2:
        raise ValueError("pts_i must have shape (N, 2)")
    if init_pts_j is None:
        guess_j = pts_src.copy()
    else:
        guess_j = np.asarray(init_pts_j, dtype=np.float32)
        if guess_j.shape != pts_src.shape:
            raise ValueError("init_pts_j must match pts_i shape")

    n_pts = pts_src.shape[0]
    if n_pts == 0:
        return KltTrackResult(
            pts_j_px=np.empty((0, 2), dtype=np.float32),
            valid_mask=np.empty(0, dtype=bool),
            fb_error_px=np.empty(0, dtype=np.float32),
            lambda_min=np.empty(0, dtype=np.float32),
        )

    grads_i = [compute_gradients(lvl) for lvl in pyr_i]
    pts_j, valid_fwd, lmin = _track_single_direction(pyr_i, grads_i, pyr_j, pts_src, guess_j, cfg)
    fb_err = np.full(n_pts, np.float32(np.inf), dtype=np.float32)
    if run_fb_check:
        grads_j = [compute_gradients(lvl) for lvl in pyr_j]
        pts_back, valid_bwd, _ = _track_single_direction(pyr_j, grads_j, pyr_i, pts_j, pts_src, cfg)
        diff = pts_src - pts_back
        fb_err = np.sqrt(diff[:, 0] * diff[:, 0] + diff[:, 1] * diff[:, 1]).astype(np.float32)
        valid = valid_fwd & valid_bwd & (fb_err <= np.float32(cfg.tau_fb_px))
    else:
        fb_err[valid_fwd] = np.float32(0.0)
        valid = valid_fwd

    return KltTrackResult(
        pts_j_px=pts_j,
        valid_mask=valid,
        fb_error_px=fb_err,
        lambda_min=lmin,
    )


def compute_derotated_flow_and_expansion(
    u_bar_i: Float64Array,
    u_bar_j: Float64Array,
    d_r_cj_ci: Float64Array,
    dt_ij_s: float,
    cfg: KltConfig,
) -> FlowExpansionResult:
    """Finite-rotation gyro derotation and 5-iter Huber-IRLS expansion rate alpha_z (Spec §3.2)."""
    ui = np.asarray(u_bar_i, dtype=np.float64)
    uj = np.asarray(u_bar_j, dtype=np.float64)
    rot = np.asarray(d_r_cj_ci, dtype=np.float64)
    if ui.ndim != 2 or ui.shape[1] != 2 or uj.shape != ui.shape:
        raise ValueError("u_bar_i and u_bar_j must have matching shape (N, 2)")
    if rot.shape != (3, 3) or not np.all(np.isfinite(rot)):
        raise ValueError("d_r_cj_ci must be a finite (3, 3) matrix")
    if not math.isfinite(dt_ij_s) or dt_ij_s <= 0.0:
        return FlowExpansionResult(
            alpha_x_s_inv=0.0,
            alpha_y_s_inv=0.0,
            alpha_z_s_inv=0.0,
            expansion_rate_s_inv=0.0,
            z_dot_over_z_s_inv=0.0,
            residual_flow_s_inv=np.empty((0, 2), dtype=np.float64),
            derotated_disp_norm=np.empty(0, dtype=np.float64),
            valid=False,
            num_tracks=0,
        )

    finite_mask = np.all(np.isfinite(ui), axis=1) & np.all(np.isfinite(uj), axis=1)
    ui_f = ui[finite_mask]
    uj_f = uj[finite_mask]
    n_pts = ui_f.shape[0]
    if n_pts == 0:
        return FlowExpansionResult(
            alpha_x_s_inv=0.0,
            alpha_y_s_inv=0.0,
            alpha_z_s_inv=0.0,
            expansion_rate_s_inv=0.0,
            z_dot_over_z_s_inv=0.0,
            residual_flow_s_inv=np.empty((0, 2), dtype=np.float64),
            derotated_disp_norm=np.empty(0, dtype=np.float64),
            valid=False,
            num_tracks=0,
        )

    # Rotate homogeneous normalized rays: u_i^rot = pi(dR_CjCi @ [x, y, 1]^T).
    ones = np.ones((n_pts, 1), dtype=np.float64)
    u_hom = np.hstack((ui_f, ones))
    rot_hom = (rot @ u_hom.T).T
    pos_z = rot_hom[:, 2] > 1e-6
    ui_f = ui_f[pos_z]
    uj_f = uj_f[pos_z]
    rot_hom = rot_hom[pos_z]
    n_valid = ui_f.shape[0]

    u_rot = rot_hom[:, 0:2] / rot_hom[:, 2:3]
    disp = uj_f - u_rot
    disp_norm = np.linalg.norm(disp, axis=1)
    u_dot = disp / dt_ij_s

    if n_valid < cfg.min_flow_tracks:
        return FlowExpansionResult(
            alpha_x_s_inv=0.0,
            alpha_y_s_inv=0.0,
            alpha_z_s_inv=0.0,
            expansion_rate_s_inv=0.0,
            z_dot_over_z_s_inv=0.0,
            residual_flow_s_inv=u_dot,
            derotated_disp_norm=disp_norm,
            valid=False,
            num_tracks=n_valid,
        )

    # Build 2N x 3 design matrix: [-1, 0, x; 0, -1, y] @ [ax, ay, az]^T = [xdot, ydot]^T.
    a_mat = np.zeros((2 * n_valid, 3), dtype=np.float64)
    a_mat[0::2, 0] = -1.0
    a_mat[0::2, 2] = ui_f[:, 0]
    a_mat[1::2, 1] = -1.0
    a_mat[1::2, 2] = ui_f[:, 1]
    b_vec = u_dot.reshape(-1)

    weights = np.ones(n_valid, dtype=np.float64)
    alpha = np.zeros(3, dtype=np.float64)
    delta = cfg.flow_huber_delta_rad_s
    reg = 1e-12 * np.eye(3, dtype=np.float64)

    for _ in range(cfg.flow_huber_iters):
        w_rep = np.repeat(weights, 2)
        aw = a_mat * w_rep[:, None]
        lhs = aw.T @ a_mat + reg
        rhs = aw.T @ b_vec
        alpha = np.linalg.solve(lhs, rhs)
        res = (b_vec - a_mat @ alpha).reshape(n_valid, 2)
        res_norm = np.linalg.norm(res, axis=1)
        weights = np.where(res_norm <= delta, 1.0, delta / np.maximum(res_norm, 1e-15))

    residual_flow = (b_vec - a_mat @ alpha).reshape(n_valid, 2)
    alpha_z = float(alpha[2])
    return FlowExpansionResult(
        alpha_x_s_inv=float(alpha[0]),
        alpha_y_s_inv=float(alpha[1]),
        alpha_z_s_inv=alpha_z,
        expansion_rate_s_inv=alpha_z,
        z_dot_over_z_s_inv=-alpha_z,
        residual_flow_s_inv=residual_flow,
        derotated_disp_norm=disp_norm,
        valid=bool(np.all(np.isfinite(alpha))),
        num_tracks=n_valid,
    )
