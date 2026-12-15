"""
100% software / camera-only site self-calibration for zero-config deployments:
  1. Daylight Boot Sweep: pan-indexed visual yard-ceiling / treeline profile
     (yard_top_mrad(pan)) + camera roll estimation + home-view scene fingerprint
     to detect site relocation across reboots.
  2. 5'9" (1.7526 m) Walk-Test Metric Fit: exact projective Huber-IRLS regression
     from MegaDetector PERSON boxes to solve camera_mount_height_m and
     ground_slope_mrad with zero small-angle approximation.
  3. Passive Stadia-to-Ground Convergence: fully hands-off fallback that uses
     stadia range safely on an uncalibrated site until enough wildlife observations
     across depth converge on (camera_mount_height_m, ground_slope_mrad).
"""

import base64
from dataclasses import asdict, dataclass, field, replace
import json
import logging
import math
import os
import shutil
import threading
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from bombardeer_pkg.config import BallisticsConfig, BombardeerConfig, CameraConfig, OpticsConfig
from bombardeer_pkg.control.ballistics import fit_ballistics_2d, simulate_ground_impact_2d

log = logging.getLogger("Bombardeer")

# Operator default height: 5'9" = 69 inches = 1.7526 m
DEFAULT_OPERATOR_HEIGHT_M = 69.0 * 0.0254  # 1.7526 m


@dataclass
class SiteCalibrationData:
    """Persisted site-specific calibration profile saved in site_calibration.json."""

    version: int = 1
    updated_unix: float = 0.0
    boot_sweep_completed: bool = False
    site_fingerprint: List[float] = field(default_factory=list)
    yard_top_profile: Dict[str, float] = field(default_factory=dict)  # str(pan_mrad) -> yard_top_mrad
    roll_mrad: float = 0.0
    metric_source: str = "UNSET"  # "UNSET" | "PASSIVE_STADIA" | "WALK_TEST"
    camera_mount_height_m: Optional[float] = None
    ground_slope_mrad: Optional[float] = None
    operator_height_m: float = DEFAULT_OPERATOR_HEIGHT_M
    walk_test_samples: int = 0
    walk_test_residual_mrad: float = 0.0
    passive_samples: int = 0
    landmark_pin: Optional[Dict[str, float]] = None
    # Ballistic impact calibration (Shoot & Stand on Impact)
    ballistics_source: str = "UNSET"  # "UNSET" | "IMPACT_CAL"
    muzzle_velocity_m_s: Optional[float] = None
    drag_k: Optional[float] = None
    tilt_calibration_trim_mrad: Optional[float] = None
    pan_offset_mrad: Optional[float] = None
    ballistic_rms_m: float = 0.0
    ballistic_shots: List[Dict[str, float]] = field(default_factory=list)
    # Appearance-verified static tree-trunk masks (world angles + 16x32 gray patch)
    static_trunk_masks: List[Dict[str, object]] = field(default_factory=list)


def compute_scene_fingerprint(frame_bgr_or_rgb: np.ndarray) -> List[float]:
    """
    Computes a lighting-invariant 16x9 normalized luma signature of the upper/mid
    scene (excluding the lower foreground band and right-side barrel) so rebooting
    in a new physical location triggers fresh auto-calibration.
    """
    h, w = frame_bgr_or_rgb.shape[:2]
    gray = cv2.cvtColor(frame_bgr_or_rgb, cv2.COLOR_BGR2GRAY) if frame_bgr_or_rgb.ndim == 3 else frame_bgr_or_rgb
    roi = gray[int(0.08 * h):int(0.75 * h), int(0.05 * w):int(0.78 * w)]
    small = cv2.resize(roi, (16, 9), interpolation=cv2.INTER_AREA).astype(np.float32).reshape(-1)
    mean = float(small.mean())
    std = float(small.std())
    if std < 1e-3:
        return [0.0] * int(small.size)
    normed = (small - mean) / std
    return [round(float(v), 4) for v in normed]


def compare_scene_fingerprints(fp_a: List[float], fp_b: List[float]) -> float:
    """Returns Pearson correlation in [-1.0, 1.0] between two scene fingerprints."""
    if not fp_a or not fp_b or len(fp_a) != len(fp_b):
        return 0.0
    a = np.asarray(fp_a, dtype=np.float64)
    b = np.asarray(fp_b, dtype=np.float64)
    na = float(np.linalg.norm(a))
    nb = float(np.linalg.norm(b))
    if na < 1e-6 or nb < 1e-6:
        return 0.0
    return float(np.clip(np.dot(a, b) / (na * nb), -1.0, 1.0))


def estimate_daylight_horizon_and_roll(
    frame_bgr_or_rgb: np.ndarray,
    cam: CameraConfig,
    optics: OpticsConfig,
    tilt_mrad: float = 0.0,
) -> Tuple[Optional[float], Optional[float], float, float]:
    """
    All-season, all-weather daylight horizon / far-ground-edge and camera-roll estimator.

    Combines four soft physical cues across 24 vertical strips and solves a smooth
    horizontal contour via 1D dynamic programming (Viterbi):
      1. Bimodal / two-cluster Lab ground appearance model (handles multi-surface
         yards like grass + gravel driveway/brick walk or sunlit + shadowed lawn
         without bloating spread) with asymmetric L* weighting so darker woods are
         separated while brighter sunlit far pasture stays ground.
      2. Medium-scale (1/4 res) vertical gradient & orientation anisotropy
         gx/(gx+gy), separating foreshortened horizontal ground (pasture, gravel,
         cast shadows, NoIR pink grass) from vertical trunks/woods/foliage.
      3. Snow-safe sky likelihood (suppressed when the lower yard itself is snow-bright).
      4. Local vertical texture/luma boundary contrast bonus across the candidate edge.
    """
    h, w = frame_bgr_or_rgb.shape[:2]
    is_color = (frame_bgr_or_rgb.ndim == 3 and frame_bgr_or_rgb.shape[2] >= 3)
    gray_u8 = cv2.cvtColor(frame_bgr_or_rgb, cv2.COLOR_BGR2GRAY) if is_color else frame_bgr_or_rgb
    gray = gray_u8.astype(np.float32)

    mean_luma = float(gray.mean())
    std_luma = float(gray.std())
    if mean_luma < 45.0 or std_luma < 14.0:
        return None, None, 0.0, 0.0

    # Exclude far-right barrel zone and lower foreground mount/rail band
    x_start = int(0.05 * w)
    x_end = int(0.78 * w)
    y_min = int(0.10 * h)
    y_max = int(0.76 * h)
    gnd_y0, gnd_y1 = int(0.58 * h), int(0.76 * h)

    blur = cv2.GaussianBlur(gray, (9, 9), 0)
    abs_gx3 = np.abs(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3))
    abs_gy3 = np.abs(cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3))

    # Medium-scale (1/4 res) gradients capture tree trunks, woods, and foliage clumps
    # while smoothing out fine grass-blade noise.
    sw, sh = max(32, w // 4), max(24, h // 4)
    g_small = cv2.resize(gray, (sw, sh), interpolation=cv2.INTER_AREA)
    gx_med = cv2.resize(np.abs(cv2.Sobel(g_small, cv2.CV_32F, 1, 0, ksize=3)), (w, h), interpolation=cv2.INTER_LINEAR)
    gy_med = cv2.resize(np.abs(cv2.Sobel(g_small, cv2.CV_32F, 0, 1, ksize=3)), (w, h), interpolation=cv2.INTER_LINEAR)

    # 1. Two-cluster shadow/driveway-aware ground appearance model
    is_snow_ground = False
    if is_color:
        lab = cv2.cvtColor(frame_bgr_or_rgb, cv2.COLOR_BGR2LAB).astype(np.float32)
        g_sub = lab[gnd_y0:gnd_y1:4, x_start:x_end:4].reshape(-1, 3)
        g_med = np.median(g_sub, axis=0)
        g_mad = np.median(np.abs(g_sub - g_med), axis=0)

        l_p20, l_p80 = np.percentile(g_sub[:, 0], [20, 80])
        if (l_p80 - l_p20) >= 32.0:
            c0 = np.median(g_sub[g_sub[:, 0] <= np.median(g_sub[:, 0])], axis=0)
            c1 = np.median(g_sub[g_sub[:, 0] > np.median(g_sub[:, 0])], axis=0)
            m0 = np.ones(len(g_sub), dtype=bool)
            for _ in range(5):
                m0 = np.sum((g_sub - c0) ** 2, axis=1) <= np.sum((g_sub - c1) ** 2, axis=1)
                if np.count_nonzero(m0) < 20 or np.count_nonzero(~m0) < 20:
                    break
                c0 = g_sub[m0].mean(axis=0)
                c1 = g_sub[~m0].mean(axis=0)
            clusters = []
            for mask in (m0, ~m0):
                if np.count_nonzero(mask) >= max(20, int(0.12 * len(g_sub))):
                    pts = g_sub[mask]
                    med_c = np.median(pts, axis=0)
                    mad_c = np.median(np.abs(pts - med_c), axis=0)
                    clusters.append((med_c, mad_c))
            if not clusters:
                clusters = [(g_med, g_mad)]
        else:
            clusters = [(g_med, g_mad)]

        # Normalized distance to nearest ground cluster with asymmetric L* weighting:
        # darker woods keep full adaptive weight; brighter sunlit far pasture uses gentler weight
        # (bright sky is handled separately by p_sky).
        norm_dists = []
        for med_c, mad_c in clusters:
            mad_l = float(mad_c[0])
            w_l_dark = float(np.clip(0.55 - 0.020 * max(0.0, mad_l - 8.0), 0.22, 0.55))
            w_l_bright = 0.22
            raw_dl = lab[:, :, 0] - med_c[0]
            dl = np.where(raw_dl < 0.0, raw_dl * w_l_dark, raw_dl * w_l_bright)
            da = (lab[:, :, 1] - med_c[1]) * 1.15
            db = (lab[:, :, 2] - med_c[2]) * 1.15
            dc = np.sqrt(dl * dl + da * da + db * db)
            w_mad = math.sqrt((w_l_dark * mad_l) ** 2 + (1.15 * float(mad_c[1])) ** 2 + (1.15 * float(mad_c[2])) ** 2)
            th_c = max(16.0, min(28.0, w_mad * 2.7))
            norm_dists.append(dc / th_c)
        d_norm = np.min(norm_dists, axis=0)

        g_chroma = math.hypot(float(g_med[1]) - 128.0, float(g_med[2]) - 128.0)
        is_snow_ground = (float(g_med[0]) >= 180.0) and (g_chroma <= 10.0)

        b_ch = frame_bgr_or_rgb[:, :, 0].astype(np.float32)
        r_ch = frame_bgr_or_rgb[:, :, 2].astype(np.float32)
        is_not_warm_grass = (b_ch >= (r_ch - 4.0)).astype(np.float32)
        l_chan = lab[:, :, 0]
    else:
        g_patch = blur[gnd_y0:gnd_y1, x_start:x_end]
        g_med_l = float(np.median(g_patch))
        g_mad_l = float(np.median(np.abs(g_patch - g_med_l)))
        th_c = max(18.0, min(42.0, g_mad_l * 3.0))
        d_norm = np.abs(blur - g_med_l) / th_c
        is_snow_ground = g_med_l >= 185.0
        is_not_warm_grass = np.ones((h, w), dtype=np.float32)
        l_chan = blur

    # 2. Sky reference (upper 22% of frame)
    top_luma_ref = float(np.percentile(blur[:int(0.22 * h), x_start:x_end], 85))
    sky_thresh = max(135.0, 0.80 * top_luma_ref)

    # 3. Ground texture baselines (35th percentile avoids coarse foreground gravel blinding woods)
    gnd_gx_med_ref = float(np.percentile(gx_med[gnd_y0:gnd_y1, x_start:x_end], 35))
    gnd_gx3_ref = float(np.percentile(abs_gx3[gnd_y0:gnd_y1, x_start:x_end], 50))
    gx_med_thresh = max(18.0, min(28.0, gnd_gx_med_ref * 1.85))
    gx3_thresh = max(24.0, gnd_gx3_ref * 2.2)

    n_strips = 24
    strip_edges = np.linspace(x_start, x_end, n_strips + 1, dtype=int)
    ys = np.arange(y_min + 20, y_max - 20)
    if ys.size < 10:
        return None, None, 0.0, 0.0

    kernel = np.ones(15, dtype=np.float32) / 15.0
    strip_scores = np.zeros((n_strips, ys.size), dtype=np.float32)
    valid_strips = []

    for i in range(n_strips):
        xs, xe = int(strip_edges[i]), int(strip_edges[i + 1])
        if xe <= xs:
            continue

        col_luma = blur[:, xs:xe].mean(axis=1)
        col_cool = is_not_warm_grass[:, xs:xe].mean(axis=1)
        col_dn = np.convolve(d_norm[:, xs:xe].mean(axis=1), kernel, mode="same")
        col_gx3 = np.convolve(abs_gx3[:, xs:xe].mean(axis=1), kernel, mode="same")
        col_gy3 = np.convolve(abs_gy3[:, xs:xe].mean(axis=1), kernel, mode="same")
        col_gxm = np.convolve(gx_med[:, xs:xe].mean(axis=1), kernel, mode="same")
        col_gym = np.convolve(gy_med[:, xs:xe].mean(axis=1), kernel, mode="same")
        col_l = np.convolve(l_chan[:, xs:xe].mean(axis=1), kernel, mode="same")

        if is_snow_ground:
            p_sky = np.zeros(h, dtype=np.float32)
        else:
            p_sky = (
                np.clip((col_luma - (sky_thresh - 12.0)) / 24.0, 0.0, 1.0)
                * np.clip((col_cool - 0.35) / 0.30, 0.0, 1.0)
            )

        aniso_m = col_gxm / (col_gxm + col_gym + 1e-3)

        # Temper appearance penalty on strongly horizontal foreshortened ground (far pastures/fields)
        horiz_discount = np.clip((aniso_m - 0.24) / 0.14, 0.55, 1.0)
        p_app = np.clip((col_dn - 0.80) / 0.55, 0.0, 1.0) * horiz_discount

        # Vertical / isotropic structure cues (trunks, woods, evergreens, buildings vs ground)
        p_vert_tex = (
            np.clip((col_gxm - (0.75 * gx_med_thresh)) / max(7.0, 0.60 * gx_med_thresh), 0.0, 1.0)
            * np.clip((aniso_m - 0.34) / 0.12, 0.0, 1.0)
        )
        p_vert_dom = (
            np.clip((aniso_m - 0.42) / 0.10, 0.0, 1.0)
            * np.clip((col_gxm - 14.0) / 8.0, 0.0, 1.0)
        )
        p_tex_fine = (
            np.clip((col_gx3 - (0.80 * gx3_thresh)) / max(10.0, 0.70 * gx3_thresh), 0.0, 1.0)
            * np.clip((col_gx3 / np.maximum(col_gy3, 1.0) - 0.55) / 0.25, 0.0, 1.0)
        )
        p_struct = np.maximum(np.maximum(p_vert_tex, p_vert_dom), p_tex_fine)
        p_non_gnd = np.maximum(p_sky, np.maximum(p_app, p_struct))

        cs = np.concatenate([[0.0], np.cumsum(p_non_gnd)])
        above_ng = cs[ys] - cs[y_min]
        below_g = (y_max - ys) - (cs[y_max] - cs[ys])
        region_score = (above_ng + below_g) / float(max(1, y_max - y_min))

        win = 20
        l_above = np.array([col_l[max(0, y - win):y].mean() for y in ys], dtype=np.float32)
        l_below = np.array([col_l[y:min(h, y + win)].mean() for y in ys], dtype=np.float32)
        gxm_above = np.array([col_gxm[max(0, y - win):y].mean() for y in ys], dtype=np.float32)
        gxm_below = np.array([col_gxm[y:min(h, y + win)].mean() for y in ys], dtype=np.float32)
        step_l = np.clip(np.abs(l_below - l_above) / 60.0, 0.0, 1.0)
        step_tex = np.clip((gxm_above - gxm_below) / 25.0, 0.0, 1.0)
        edge_bonus = 0.03 * step_l + 0.06 * step_tex

        strip_scores[i] = region_score + edge_bonus
        valid_strips.append(i)

    if len(valid_strips) < 4:
        return None, None, 0.0, 0.0

    # 4. 1D Dynamic Programming (Viterbi) across strips for a smooth continuous ground edge
    n_y = ys.size
    dp = np.full((len(valid_strips), n_y), -1e9, dtype=np.float32)
    backptr = np.zeros((len(valid_strips), n_y), dtype=np.int32)
    dp[0] = strip_scores[valid_strips[0]]

    max_step_px = 18
    smooth_lambda = 0.0025

    for k in range(1, len(valid_strips)):
        sc = strip_scores[valid_strips[k]]
        prev = dp[k - 1]
        for j in range(n_y):
            j0 = max(0, j - max_step_px)
            j1 = min(n_y, j + max_step_px + 1)
            offsets = np.abs(np.arange(j0, j1) - j).astype(np.float32)
            cand = prev[j0:j1] - smooth_lambda * offsets
            best_rel = int(np.argmax(cand))
            dp[k, j] = sc[j] + cand[best_rel]
            backptr[k, j] = j0 + best_rel

    path_idx = np.zeros(len(valid_strips), dtype=np.int32)
    path_idx[-1] = int(np.argmax(dp[-1]))
    for k in range(len(valid_strips) - 2, -1, -1):
        path_idx[k] = backptr[k + 1, path_idx[k + 1]]

    contour_y = ys[path_idx].astype(np.float64)
    inner = contour_y[(contour_y > (y_min + 24)) & (contour_y < (y_max - 24))]
    if inner.size < 4:
        return None, None, 0.0, 0.0

    med_y = float(np.median(inner))
    mad_y = float(np.median(np.abs(inner - med_y)))
    inliers = inner[np.abs(inner - med_y) <= max(25.0, 2.5 * mad_y)]
    yard_top_y = float(np.median(inliers)) if inliers.size >= 4 else med_y

    # Scale to canonical 1280x720 if frame height differs
    y_720 = yard_top_y * (float(cam.frame_height) / float(h))
    opt_dep_mrad = math.atan2(y_720 - cam.optical_center[1], optics.focal_length_px) * 1000.0
    yard_top_mrad = float(np.clip(opt_dep_mrad - float(tilt_mrad), -320.0, 320.0))

    # --- Camera Roll Estimation from Smooth Near-Vertical Edges (trunks, posts, corners) ---
    roll_roi = cv2.GaussianBlur(gray_u8[int(0.12 * h):int(0.72 * h), x_start:x_end], (5, 5), 1.2)
    rgx = cv2.Sobel(roll_roi, cv2.CV_32F, 1, 0, ksize=5)
    rgy = cv2.Sobel(roll_roi, cv2.CV_32F, 0, 1, ksize=5)
    rmag = np.hypot(rgx, rgy)
    rmag_thresh = max(80.0, float(np.percentile(rmag, 92)))
    vert_mask = (rmag >= rmag_thresh) & (np.abs(rgx) > 3.0 * np.abs(rgy))
    roll_rad = 0.0
    if np.count_nonzero(vert_mask) >= 150:
        angles = np.arctan2(rgy[vert_mask], rgx[vert_mask])
        angles = np.where(angles > (math.pi / 2.0), angles - math.pi, angles)
        angles = np.where(angles < -(math.pi / 2.0), angles + math.pi, angles)
        near_v = angles[np.abs(angles) <= math.radians(12.0)]
        if near_v.size >= 80:
            roll_rad = float(np.median(near_v))

    roll_mrad = float(np.clip(roll_rad * 1000.0, -210.0, 210.0))
    spread_score = max(0.0, 1.0 - (mad_y / 100.0))
    luma_score = min(1.0, (mean_luma - 45.0) / 50.0)
    confidence = float(np.clip(0.55 * spread_score + 0.45 * luma_score, 0.0, 1.0))
    return y_720, yard_top_mrad, roll_mrad, confidence


def fit_ground_plane_huber(
    inv_z_samples: List[float],
    tan_dep_samples: List[float],
    min_samples: int = 6,
    min_depth_span_m: float = 3.0,
    min_height_m: float = 0.35,
    max_height_m: float = 6.0,
    max_abs_slope_mrad: float = 250.0,
    sample_weights: Optional[List[float]] = None,
    weight_by_depth: bool = True,
) -> Optional[Tuple[float, float, float]]:
    """
    Exact projective Huber-IRLS fit of the ground plane equation:
        tan(dep_feet) = tan(ground_slope) + camera_mount_height_m * (1 / Z)

    Returns (camera_mount_height_m, ground_slope_mrad, rms_residual_mrad) or None
    if sample count, depth spread, or physical bounds are not satisfied.
    """
    if len(inv_z_samples) < min_samples or len(inv_z_samples) != len(tan_dep_samples):
        return None

    u = np.asarray(inv_z_samples, dtype=np.float64)
    v = np.asarray(tan_dep_samples, dtype=np.float64)
    valid = np.isfinite(u) & np.isfinite(v) & (u > 0.005) & (u < 0.60)
    u = u[valid]
    v = v[valid]
    if u.size < min_samples:
        return None

    depths = 1.0 / u
    depth_span = float(np.percentile(depths, 90) - np.percentile(depths, 10))
    if depth_span < min_depth_span_m:
        return None

    if sample_weights is not None and len(sample_weights) == len(inv_z_samples):
        base_w = np.asarray(sample_weights, dtype=np.float64)[valid]
        base_w = np.where(np.isfinite(base_w) & (base_w > 0.0), base_w, 1.0)
    elif weight_by_depth:
        # Give distant samples (15-40m) stronger leverage on the ground_slope intercept
        base_w = np.clip(np.sqrt(depths / 10.0), 0.75, 2.2)
    else:
        base_w = np.ones_like(u)

    A = np.column_stack([np.ones_like(u), u])
    w = base_w.copy()
    sol = np.zeros(2, dtype=np.float64)
    delta = 0.012  # ~12 mrad Huber threshold

    # Stage 1: 6 convex Huber IRLS iterations for a globally convergent initial fit
    for _ in range(6):
        sw = np.sqrt(w)
        Aw = A * sw[:, None]
        vw = v * sw
        try:
            sol, _, _, _ = np.linalg.lstsq(Aw, vw, rcond=None)
        except np.linalg.LinAlgError:
            return None
        resid = v - (A @ sol)
        abs_r = np.abs(resid)
        huber_w = np.where(abs_r <= delta, 1.0, delta / np.maximum(abs_r, 1e-9))
        w = base_w * huber_w

    # Stage 2: 4 redescending Tukey biweight polish iterations so high-leverage
    # crouched or corrupted PERSON boxes receive zero weight instead of pulling slope
    resid = v - (A @ sol)
    mad = float(np.median(np.abs(resid)))
    c_tukey = max(0.025, 4.685 * 1.4826 * mad)
    for _ in range(4):
        abs_r = np.abs(v - (A @ sol))
        ratio = abs_r / c_tukey
        tukey_w = np.where(ratio < 1.0, (1.0 - ratio * ratio) ** 2, 0.0)
        w_try = base_w * tukey_w
        if np.count_nonzero(w_try > 1e-6) < max(4, min_samples // 2):
            break
        w = w_try
        sw = np.sqrt(w)
        try:
            sol, _, _, _ = np.linalg.lstsq(A * sw[:, None], v * sw, rcond=None)
        except np.linalg.LinAlgError:
            break

    tan_slope = float(sol[0])
    height_m = float(sol[1])
    slope_mrad = math.atan(tan_slope) * 1000.0

    if not (min_height_m <= height_m <= max_height_m):
        return None
    if abs(slope_mrad) > max_abs_slope_mrad:
        return None

    # Weighted angular RMS residual in mrad
    pred_ang = np.arctan(A @ sol) * 1000.0
    obs_ang = np.arctan(v) * 1000.0
    rms_mrad = float(math.sqrt(float(np.average((obs_ang - pred_ang) ** 2, weights=w))))
    return height_m, slope_mrad, rms_mrad


def _interpolate_pan_profile(profile: Dict[str, float], pan_mrad: float) -> Optional[float]:
    if not profile:
        return None
    pts = sorted((float(k), float(v)) for k, v in profile.items())
    if len(pts) == 1 or pan_mrad <= pts[0][0]:
        return pts[0][1]
    if pan_mrad >= pts[-1][0]:
        return pts[-1][1]
    for i in range(len(pts) - 1):
        p0, v0 = pts[i]
        p1, v1 = pts[i + 1]
        if p0 <= pan_mrad <= p1:
            if abs(p1 - p0) < 1e-6:
                return v0
            alpha = (pan_mrad - p0) / (p1 - p0)
            return v0 + alpha * (v1 - v0)
    return pts[-1][1]




def extract_trunk_patch(
    frame_bgr_or_rgb: np.ndarray,
    box_xyxy,
    patch_w: int = 16,
    patch_h: int = 32,
    pad_px: int = 0,
) -> Optional[np.ndarray]:
    """
    Extracts a normalized grayscale patch around a candidate trunk box (with ~20%
    context expansion) for appearance-verified static trunk suppression.
    If pad_px > 0, returns a (patch_h + 2*pad_px, patch_w + 2*pad_px) search patch
    so template matching tolerates small 1-2 px camera jitter or wind sway.
    """
    if frame_bgr_or_rgb is None or frame_bgr_or_rgb.size == 0:
        return None
    h, w = frame_bgr_or_rgb.shape[:2]
    bx1, by1, bx2, by2 = [float(v) for v in box_xyxy]
    bw = max(4.0, bx2 - bx1)
    bh = max(4.0, by2 - by1)
    ctx_x = max(4.0, 0.25 * bw)
    ctx_y = max(4.0, 0.20 * bh)

    # Extra source margin when returning a padded search region
    extra_x = (pad_px / float(max(1, patch_w))) * (bw + 2.0 * ctx_x) if pad_px > 0 else 0.0
    extra_y = (pad_px / float(max(1, patch_h))) * (bh + 2.0 * ctx_y) if pad_px > 0 else 0.0

    x1 = max(0, int(math.floor(bx1 - ctx_x - extra_x)))
    y1 = max(0, int(math.floor(by1 - ctx_y - extra_y)))
    x2 = min(w, int(math.ceil(bx2 + ctx_x + extra_x)))
    y2 = min(h, int(math.ceil(by2 + ctx_y + extra_y)))
    if (x2 - x1) < 4 or (y2 - y1) < 4:
        return None

    roi = frame_bgr_or_rgb[y1:y2, x1:x2]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi
    out_w = patch_w + 2 * pad_px
    out_h = patch_h + 2 * pad_px
    return cv2.resize(gray, (out_w, out_h), interpolation=cv2.INTER_AREA)


def encode_trunk_patch(patch: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(patch, dtype=np.uint8).tobytes()).decode("ascii")


def decode_trunk_patch(b64_str: str, patch_w: int = 16, patch_h: int = 32) -> Optional[np.ndarray]:
    if not isinstance(b64_str, str) or not b64_str:
        return None
    try:
        raw = base64.b64decode(b64_str.encode("ascii"))
        if len(raw) != (patch_w * patch_h):
            return None
        return np.frombuffer(raw, dtype=np.uint8).reshape((patch_h, patch_w)).copy()
    except Exception:
        return None


def match_trunk_patch_aligned(
    saved_patch: np.ndarray, live_search_patch: np.ndarray
) -> Tuple[float, Optional[np.ndarray]]:
    """
    Computes normalized cross-correlation (cv2.TM_CCOEFF_NORMED) between a saved
    empty-yard trunk patch and a live search patch, returning (max_corr, aligned_live_patch).
    Fails safe (0.0, None) on flat or low-contrast regions so dark/occluded frames
    never falsely suppress a person or corrupt the gradual-drift working patch.
    """
    if saved_patch is None or live_search_patch is None:
        return 0.0, None
    sh, sw = saved_patch.shape[:2]
    if live_search_patch.shape[0] < sh or live_search_patch.shape[1] < sw:
        return 0.0, None
    if float(saved_patch.std()) < 6.0 or float(live_search_patch.std()) < 6.0:
        return 0.0, None
    res = cv2.matchTemplate(live_search_patch, saved_patch, cv2.TM_CCOEFF_NORMED)
    _, max_val, _, (mx, my) = cv2.minMaxLoc(res)
    aligned = live_search_patch[my:my + sh, mx:mx + sw].copy()
    return float(max_val), aligned


def compare_trunk_patch_live(saved_patch: np.ndarray, live_search_patch: np.ndarray) -> float:
    """Returns normalized cross-correlation between a saved trunk patch and a live search patch."""
    corr, _ = match_trunk_patch_aligned(saved_patch, live_search_patch)
    return corr


def solve_tilt_for_ground_range_mrad(
    target_range_m: float,
    v0_m_s: float,
    drag_k: float,
    tilt_trim_mrad: float,
    camera_mount_height_m: float,
    ground_slope_mrad: float,
    gravity_m_s2: float = 9.81,
    tilt_min_mrad: int = -420,
    tilt_max_mrad: int = 400,
) -> int:
    """
    Solves commanded turret tilt (mrad) so a projectile launched from
    camera_mount_height_m over ground_slope_mrad impacts at slant distance
    target_range_m. Uses 1D bisection over launch elevation in [-550, +350] mrad.
    """
    h_cam = max(0.35, float(camera_mount_height_m))
    slope_rad = float(ground_slope_mrad) / 1000.0
    target_r = max(3.0, float(target_range_m))

    def _impact_r(launch_rad: float) -> float:
        x_p, y_p, _ = simulate_ground_impact_2d(
            v0_m_s, drag_k, launch_rad, h_cam, slope_rad, gravity_m_s2=gravity_m_s2, dt=0.004
        )
        return math.hypot(x_p, y_p - h_cam)

    lo, hi = -0.55, 0.35
    if _impact_r(lo) >= target_r:
        launch_rad = lo
    elif _impact_r(hi) <= target_r:
        launch_rad = hi
    else:
        for _ in range(18):
            mid = 0.5 * (lo + hi)
            if _impact_r(mid) < target_r:
                lo = mid
            else:
                hi = mid
        launch_rad = 0.5 * (lo + hi)

    cmd_mrad = int(round((launch_rad * 1000.0) + float(tilt_trim_mrad)))
    return max(int(tilt_min_mrad), min(int(tilt_max_mrad), cmd_mrad))


class SiteCalibrationManager:
    """
    Thread-safe lifecycle manager for zero-config site calibration:
      - Auto-loads/saves site_calibration.json alongside config.yaml.
      - Runs automatic daylight boot sweep when uncalibrated or relocated.
      - Runs interactive 5'9" Walk-Test calibration safely (disarmed + stationary).
      - Runs passive stadia-to-ground convergence as a hands-off fallback.
    """

    SWEEP_SETTLE_SEC = 0.35
    SWEEP_STOP_TIMEOUT_SEC = 4.5
    WALK_TEST_TIMEOUT_SEC = 45.0
    WALK_TEST_MIN_SAMPLES = 8
    WALK_TEST_AUTO_FINISH_SAMPLES = 16
    WALK_TEST_MIN_DEPTH_SPAN_M = 4.0
    PASSIVE_MIN_SAMPLES = 15
    PASSIVE_MIN_DEPTH_SPAN_M = 5.0
    SITE_FINGERPRINT_MATCH_CORR = 0.65
    ROLL_WARN_MRAD = 44.0  # ~2.5 deg
    WALK_TEST_BOX_PAD_PX = 1.0  # Compensates slight YOLOv9 top/bottom PERSON box padding
    BALLISTIC_DEFAULT_ANGLES_MRAD = (-160, -100, -45, 0)
    BALLISTIC_DEFAULT_TARGET_RANGES_M = (10.0, 17.0, 26.0, 35.0)
    BALLISTIC_RANGE_CLEAR_SEC = 2.0
    BALLISTIC_IMPACT_WINDOW_MAX = 12
    BALLISTIC_IMPACT_MAX_AGE_SEC = 3.0
    BALLISTIC_MIN_SHOTS = 2
    TRUNK_SCAN_DURATION_SEC = 16.0
    TRUNK_MAX_SUPPRESS_SCORE = 0.80
    TRUNK_MIN_PATCH_CORR = 0.80
    TRUNK_MATCH_TOL_MRAD = 35.0
    TRUNK_MAX_MASKS = 48
    TRUNK_MAX_PATCHES_PER_MASK = 4
    TRUNK_BANK_DIVERSITY_CORR = 0.92
    TRUNK_DRIFT_BLEND_ALPHA = 0.12
    TRUNK_DRIFT_INTERVAL_SEC = 30.0

    def __init__(self, cfg: BombardeerConfig, cal_path: Optional[str] = None, auto_boot_sweep: bool = False):
        self.cfg = cfg
        self.cal_path = cal_path or os.path.join(cfg.base_dir, "site_calibration.json")
        self.auto_boot_sweep = bool(auto_boot_sweep)
        self._lock = threading.Lock()
        self.data = SiteCalibrationData()

        # Boot sweep state machine
        self._sweep_state = "IDLE"  # IDLE | CHECK_SITE | SWEEPING | DONE
        self._sweep_stops: List[int] = []
        self._sweep_idx = 0
        self._sweep_cmd_sent = False
        self._sweep_cmd_mono = 0.0
        self._sweep_settled_since: Optional[float] = None
        self._sweep_results: Dict[str, float] = {}
        self._sweep_rolls: List[float] = []
        self._sweep_returning_home = False

        # Interactive 5'9" Walk-Test state
        self._walk_active = False
        self._walk_start_mono = 0.0
        self._walk_operator_height_m = DEFAULT_OPERATOR_HEIGHT_M
        self._walk_inv_z: List[float] = []
        self._walk_tan_dep: List[float] = []
        self._walk_last_sample_mono = 0.0

        # Passive stadia-to-ground observation buffer
        self._passive_inv_z: List[float] = []
        self._passive_tan_dep: List[float] = []
        self._passive_last_sample_mono = 0.0

        # Interactive Shoot & Stand Ballistic + Site Calibration state
        self._bal_active = False
        self._bal_state = "IDLE"  # IDLE | AIMING | READY_TO_FIRE | FIRING | WALK_TO_IMPACT
        self._bal_pan_mrad = 0
        self._bal_angles: List[int] = list(self.BALLISTIC_DEFAULT_ANGLES_MRAD)
        self._bal_target_ranges_m: List[float] = list(self.BALLISTIC_DEFAULT_TARGET_RANGES_M)
        self._bal_custom_angles: bool = False
        self._bal_idx = 0
        self._bal_operator_height_m = DEFAULT_OPERATOR_HEIGHT_M
        self._bal_cmd_mono = 0.0
        self._bal_fire_until_mono = 0.0
        self._bal_last_veto_mono = -1e9
        self._bal_fired_tilt_mrad = 0.0
        self._bal_shots: List[Dict[str, float]] = []
        self._bal_walk_inv_z: List[float] = []
        self._bal_walk_tan_dep: List[float] = []
        self._bal_last_walk_mono = 0.0
        # Recent standing-person samples for impact marking:
        # (capture_mono, x_feet, y_feet, inv_z, tan_dep, lateral_mrad)
        self._bal_impact_window: List[Tuple[float, float, float, float, float, float]] = []

        # Interactive clear-yard static trunk learning scan & volatile RAM drift cache
        self._trunk_scan_active = False
        self._trunk_scan_end_mono = 0.0
        self._trunk_scan_added = 0
        self._trunk_working_patches: Dict[int, np.ndarray] = {}
        self._trunk_last_refresh_mono: Dict[int, float] = {}
        self._trunk_passive_check_mono: float = 0.0

        self._load()
        if self.auto_boot_sweep:
            # Always check site fingerprint on first daylight home frame; sweep if new/uncalibrated
            self._sweep_state = "CHECK_SITE" if self.data.boot_sweep_completed else "PENDING_DAYLIGHT"

    # --- Persistence ---

    def _load(self):
        """Load site_calibration.json, falling back to the .bak copy if the primary is missing/corrupt
        (e.g. truncated by a power loss)."""
        for path in (self.cal_path, f"{self.cal_path}.bak"):
            if not os.path.exists(path):
                continue
            if self._load_from(path):
                if path != self.cal_path:
                    log.warning(f"[SITE-CAL] Primary calibration unreadable; restored from {path}")
                return

    def _load_from(self, path: str) -> bool:
        try:
            with open(path, "r", encoding="utf-8") as fh:
                raw = json.load(fh)
            if not isinstance(raw, dict):
                return False
            d = SiteCalibrationData()
            d.version = int(raw.get("version", 1))
            d.updated_unix = float(raw.get("updated_unix", 0.0))
            d.boot_sweep_completed = bool(raw.get("boot_sweep_completed", False))
            d.site_fingerprint = [float(x) for x in raw.get("site_fingerprint", [])]
            d.yard_top_profile = {str(k): float(v) for k, v in raw.get("yard_top_profile", {}).items()}
            d.roll_mrad = float(raw.get("roll_mrad", 0.0))
            d.metric_source = str(raw.get("metric_source", "UNSET"))
            h_val = raw.get("camera_mount_height_m")
            s_val = raw.get("ground_slope_mrad")
            d.camera_mount_height_m = float(h_val) if h_val is not None else None
            d.ground_slope_mrad = float(s_val) if s_val is not None else None
            d.operator_height_m = float(raw.get("operator_height_m", DEFAULT_OPERATOR_HEIGHT_M))
            d.walk_test_samples = int(raw.get("walk_test_samples", 0))
            d.walk_test_residual_mrad = float(raw.get("walk_test_residual_mrad", 0.0))
            d.passive_samples = int(raw.get("passive_samples", 0))
            raw_pin = raw.get("landmark_pin")
            if isinstance(raw_pin, dict) and "range_m" in raw_pin and "tan_dep" in raw_pin:
                d.landmark_pin = {str(k): float(v) for k, v in raw_pin.items()}
            d.ballistics_source = str(raw.get("ballistics_source", "UNSET"))
            v0_val = raw.get("muzzle_velocity_m_s")
            dk_val = raw.get("drag_k")
            tt_val = raw.get("tilt_calibration_trim_mrad")
            po_val = raw.get("pan_offset_mrad")
            d.muzzle_velocity_m_s = float(v0_val) if v0_val is not None else None
            d.drag_k = float(dk_val) if dk_val is not None else None
            d.tilt_calibration_trim_mrad = float(tt_val) if tt_val is not None else None
            d.pan_offset_mrad = float(po_val) if po_val is not None else None
            d.ballistic_rms_m = float(raw.get("ballistic_rms_m", 0.0))
            raw_shots = raw.get("ballistic_shots", [])
            if isinstance(raw_shots, list):
                d.ballistic_shots = [
                    {str(k): float(v) for k, v in item.items()}
                    for item in raw_shots
                    if isinstance(item, dict)
                ]
            raw_trunks = raw.get("static_trunk_masks", [])
            if isinstance(raw_trunks, list):
                loaded_trunks = []
                for item in raw_trunks[:self.TRUNK_MAX_MASKS]:
                    if not isinstance(item, dict) or "pan_mrad" not in item or "tilt_mrad" not in item:
                        continue
                    rec = dict(item)
                    bank = [p for p in rec.get("patches_b64", []) if isinstance(p, str) and p]
                    legacy = rec.get("patch_b64")
                    if not bank and isinstance(legacy, str) and legacy:
                        bank = [legacy]
                    if not bank:
                        continue
                    rec["patches_b64"] = bank[-self.TRUNK_MAX_PATCHES_PER_MASK:]
                    rec["patch_b64"] = rec["patches_b64"][-1]
                    loaded_trunks.append(rec)
                d.static_trunk_masks = loaded_trunks
            self.data = d
            log.info(
                f"[SITE-CAL] Loaded {path} | Sweep:{d.boot_sweep_completed} "
                f"Metric:{d.metric_source} H:{d.camera_mount_height_m} Slope:{d.ground_slope_mrad} Roll:{d.roll_mrad:.1f}mrad"
            )
            return True
        except Exception as exc:
            log.warning(f"[SITE-CAL] Failed to load {path}: {exc}")
            return False

    def _save_unlocked(self):
        """Power-loss-safe save: write temp file, fsync, keep previous good copy as .bak, atomic rename, fsync dir."""
        self.data.updated_unix = time.time()
        parent = os.path.dirname(os.path.abspath(self.cal_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        tmp_path = f"{self.cal_path}.tmp"
        bak_path = f"{self.cal_path}.bak"
        try:
            with open(tmp_path, "w", encoding="utf-8") as fh:
                json.dump(asdict(self.data), fh, indent=2)
                fh.flush()
                os.fsync(fh.fileno())
            if os.path.exists(self.cal_path):
                try:
                    shutil.copyfile(self.cal_path, bak_path)
                except OSError:
                    pass
            os.replace(tmp_path, self.cal_path)
            try:
                dir_fd = os.open(parent or ".", os.O_RDONLY)
                try:
                    os.fsync(dir_fd)
                finally:
                    os.close(dir_fd)
            except (OSError, AttributeError):
                pass  # Directory fsync unsupported (e.g. Windows)
        except Exception as exc:
            log.error(f"[SITE-CAL] Failed to save {self.cal_path}: {exc}")

    def _idle_sweep_state(self) -> str:
        """Sweep state to fall back to when a sweep/walk is cancelled: never auto-schedules a sweep unless opted in."""
        if self.data.boot_sweep_completed:
            return "DONE"
        return "PENDING_DAYLIGHT" if self.auto_boot_sweep else "IDLE"

    # --- Motion Ownership & Status ---

    def is_motion_owned(self) -> bool:
        """True while boot sweep, walk-test, ballistic impact cal, or trunk scan owns turret motion."""
        with self._lock:
            return self._walk_active or self._bal_active or self._trunk_scan_active or (self._sweep_state == "SWEEPING")

    def is_trunk_scan_active(self) -> bool:
        with self._lock:
            return self._trunk_scan_active

    def is_walk_test_active(self) -> bool:
        with self._lock:
            return self._walk_active

    def is_ballistic_cal_active(self) -> bool:
        with self._lock:
            return self._bal_active

    def get_hud_banner(self) -> Optional[str]:
        with self._lock:
            if self._bal_active:
                step_num = min(self._bal_idx + 1, len(self._bal_angles))
                cur_ang = self._bal_angles[min(self._bal_idx, len(self._bal_angles) - 1)] if self._bal_angles else 0
                if self._bal_state == "WALK_TO_IMPACT":
                    return f"IMPACT CAL ({step_num}/{len(self._bal_angles)}): DISARMED - Walk to impact & tap MARK IMPACT"
                if self._bal_state == "READY_TO_FIRE":
                    clear = (time.monotonic() - self._bal_last_veto_mono) >= self.BALLISTIC_RANGE_CLEAR_SEC
                    tag = "RANGE CLEAR - Ready to Fire" if clear else "LOCKED - Person/Vehicle in View"
                    return f"IMPACT CAL ({step_num}/{len(self._bal_angles)}, {cur_ang:+d}mrad): {tag}"
                return f"IMPACT CAL ({step_num}/{len(self._bal_angles)}): {self._bal_state}"
            if self._walk_active:
                depths = [1.0 / u for u in self._walk_inv_z if u > 0.01]
                span = (max(depths) - min(depths)) if len(depths) >= 2 else 0.0
                return (
                    f"WALK-TEST ({self._walk_operator_height_m * 3.28084:.2f}ft): "
                    f"{len(self._walk_inv_z)}/{self.WALK_TEST_MIN_SAMPLES}+ pts | Span:{span:.1f}m"
                )
            if self._trunk_scan_active:
                rem = max(0.0, self._trunk_scan_end_mono - time.monotonic())
                return f"TRUNK SCAN (KEEP YARD CLEAR): {rem:.1f}s left | {len(self.data.static_trunk_masks)} masked"
            if self._sweep_state == "SWEEPING":
                if self._sweep_returning_home:
                    return "SITE BOOT SWEEP: Returning home..."
                return f"SITE BOOT SWEEP: Stop {min(self._sweep_idx + 1, len(self._sweep_stops))}/{len(self._sweep_stops)}"
            return None

    def get_status_dict(self) -> dict:
        with self._lock:
            depths = [1.0 / u for u in self._walk_inv_z if u > 0.01]
            span = round((max(depths) - min(depths)) if len(depths) >= 2 else 0.0, 2)
            return {
                "sweep_state": self._sweep_state,
                "boot_sweep_completed": self.data.boot_sweep_completed,
                "yard_top_stops": len(self.data.yard_top_profile),
                "roll_mrad": round(self.data.roll_mrad, 1),
                "roll_deg": round(math.degrees(self.data.roll_mrad / 1000.0), 2),
                "metric_source": self.data.metric_source,
                "camera_mount_height_m": (
                    round(self.data.camera_mount_height_m, 3)
                    if self.data.camera_mount_height_m is not None
                    else None
                ),
                "ground_slope_mrad": (
                    round(self.data.ground_slope_mrad, 1)
                    if self.data.ground_slope_mrad is not None
                    else None
                ),
                "operator_height_m": round(self.data.operator_height_m, 4),
                "walk_test_active": self._walk_active,
                "walk_test_samples": len(self._walk_inv_z) if self._walk_active else self.data.walk_test_samples,
                "walk_test_depth_span_m": span,
                "walk_test_residual_mrad": round(self.data.walk_test_residual_mrad, 2),
                "passive_samples": len(self._passive_inv_z) if self.data.metric_source == "UNSET" else self.data.passive_samples,
                "landmark_pin": dict(self.data.landmark_pin) if self.data.landmark_pin else None,
                "ballistics_source": self.data.ballistics_source,
                "muzzle_velocity_m_s": round(self.data.muzzle_velocity_m_s, 2) if self.data.muzzle_velocity_m_s is not None else None,
                "drag_k": round(self.data.drag_k, 5) if self.data.drag_k is not None else None,
                "tilt_calibration_trim_mrad": round(self.data.tilt_calibration_trim_mrad, 1) if self.data.tilt_calibration_trim_mrad is not None else None,
                "pan_offset_mrad": round(self.data.pan_offset_mrad, 1) if self.data.pan_offset_mrad is not None else None,
                "ballistic_rms_m": round(self.data.ballistic_rms_m, 2),
                "ballistic_shots_saved": len(self.data.ballistic_shots),
                "ballistic_cal": self._get_ballistic_status_unlocked(),
                "static_trunk_count": len(self.data.static_trunk_masks),
                "trunk_scan_active": self._trunk_scan_active,
                "trunk_scan_remaining_sec": round(max(0.0, self._trunk_scan_end_mono - time.monotonic()), 1) if self._trunk_scan_active else 0.0,
                "trunk_scan_added": self._trunk_scan_added,
            }

    def _get_ballistic_status_unlocked(self) -> dict:
        now = time.monotonic()
        recent = [s for s in self._bal_impact_window if (now - s[0]) <= self.BALLISTIC_IMPACT_MAX_AGE_SEC]
        live_range_m = None
        if recent:
            med_u = float(np.median([s[3] for s in recent]))
            if med_u > 0.005:
                live_range_m = round(1.0 / med_u, 2)
        w_depths = [1.0 / u for u in self._bal_walk_inv_z if u > 0.01]
        w_span = round((max(w_depths) - min(w_depths)) if len(w_depths) >= 2 else 0.0, 2)
        cur_angle = (
            self._bal_angles[self._bal_idx]
            if (self._bal_active and self._bal_idx < len(self._bal_angles))
            else None
        )
        cur_target_r = (
            round(float(self._bal_target_ranges_m[self._bal_idx]), 1)
            if (self._bal_active and self._bal_idx < len(self._bal_target_ranges_m))
            else None
        )
        return {
            "active": self._bal_active,
            "state": self._bal_state,
            "step_index": self._bal_idx,
            "total_steps": len(self._bal_angles),
            "angles_mrad": list(self._bal_angles),
            "target_ranges_m": [round(float(r), 1) for r in self._bal_target_ranges_m],
            "current_angle_mrad": cur_angle,
            "current_target_range_m": cur_target_r,
            "pan_mrad": self._bal_pan_mrad,
            "range_clear": (now - self._bal_last_veto_mono) >= self.BALLISTIC_RANGE_CLEAR_SEC,
            "standing_samples_ready": len(recent),
            "live_person_range_m": live_range_m,
            "walk_samples": len(self._bal_walk_inv_z),
            "walk_depth_span_m": w_span,
            "shots": [dict(s) for s in self._bal_shots],
            "can_finish": len(self._bal_shots) >= self.BALLISTIC_MIN_SHOTS,
        }

    def get_ballistics_params(
        self, base_bal: BallisticsConfig, base_optics: OpticsConfig
    ) -> Tuple[BallisticsConfig, float]:
        """
        Returns (active_ballistics_config, active_tilt_calibration_trim_mrad),
        applying calibrated ballistic parameters immediately once locked.
        """
        with self._lock:
            if (
                self.data.ballistics_source == "IMPACT_CAL"
                and self.data.muzzle_velocity_m_s is not None
                and self.data.drag_k is not None
            ):
                active_bal = replace(
                    base_bal,
                    muzzle_velocity_m_s=float(self.data.muzzle_velocity_m_s),
                    drag_k=float(self.data.drag_k),
                )
                trim = (
                    float(self.data.tilt_calibration_trim_mrad)
                    if self.data.tilt_calibration_trim_mrad is not None
                    else float(base_optics.tilt_calibration_trim_mrad)
                )
                return active_bal, trim
            return base_bal, float(base_optics.tilt_calibration_trim_mrad)

    # --- Optics & Ground-Plane Projections for Runtime Consumers ---

    def get_yard_top_profile_copy(self) -> Dict[str, float]:
        """Returns a thread-safe snapshot of the pan-indexed far ground edge profile."""
        with self._lock:
            return dict(self.data.yard_top_profile)

    def get_tiling_optics(self, base_optics: OpticsConfig, pan_mrad: float) -> OpticsConfig:
        """
        Returns an OpticsConfig view for tiling.py so SCAN-12MP/SCAN-3MP tiles
        automatically hug the scanned treeline/yard ceiling at pan_mrad.
        """
        with self._lock:
            yt = _interpolate_pan_profile(self.data.yard_top_profile, pan_mrad)
            if yt is not None:
                return replace(base_optics, ground_slope_mrad=yt, horizon_y_offset_720=0.0)
            if self.data.ground_slope_mrad is not None:
                return replace(base_optics, ground_slope_mrad=self.data.ground_slope_mrad, horizon_y_offset_720=0.0)
            return base_optics

    def get_ground_plane_params(
        self, base_optics: OpticsConfig, pan_mrad: float
    ) -> Tuple[OpticsConfig, Optional[float], float, bool]:
        """
        Returns (metric_optics, yard_top_mrad, roll_mrad, use_ground_range) for
        evaluate_ground_plane().
        """
        with self._lock:
            yt = _interpolate_pan_profile(self.data.yard_top_profile, pan_mrad)
            roll = float(self.data.roll_mrad)

            if (
                self.data.metric_source in ("WALK_TEST", "PASSIVE_STADIA", "LANDMARK_PIN")
                and self.data.camera_mount_height_m is not None
                and self.data.ground_slope_mrad is not None
            ):
                metric_optics = replace(
                    base_optics,
                    camera_mount_height_m=self.data.camera_mount_height_m,
                    ground_slope_mrad=self.data.ground_slope_mrad,
                    horizon_y_offset_720=0.0,
                )
                return metric_optics, yt, roll, True

            # Uncalibrated new site: use stadia range safely until walk-test or passive convergence
            if self.data.boot_sweep_completed or self._sweep_state in ("PENDING_DAYLIGHT", "SWEEPING"):
                return base_optics, yt, roll, False

            # Legacy fallback when auto_boot_sweep is disabled and no site file exists
            return base_optics, yt, roll, True

    # --- Manual Controls (Web API / CLI) ---

    def _build_sweep_stops(self) -> List[int]:
        pmin = max(self.cfg.control.pan_min_mrad, -750)
        pmax = min(self.cfg.control.pan_max_mrad, 750)
        if pmax - pmin < 200:
            return [0]
        raw = np.linspace(pmin, pmax, 7)
        stops = sorted({int(round(x / 50.0) * 50) for x in raw} | {0})
        return stops

    def start_boot_sweep(self, force: bool = True) -> Tuple[bool, str]:
        with self._lock:
            if self._walk_active:
                return False, "Walk-test is currently active."
            if not force and self.data.boot_sweep_completed:
                return False, "Boot sweep already completed."
            self._sweep_stops = self._build_sweep_stops()
            self._sweep_idx = 0
            self._sweep_cmd_sent = False
            self._sweep_settled_since = None
            self._sweep_results = {}
            self._sweep_rolls = []
            self._sweep_returning_home = False
            self._sweep_state = "SWEEPING"
            log.info(f"[SITE-CAL] Starting daylight boot sweep across {len(self._sweep_stops)} pan stops: {self._sweep_stops}")
            return True, f"Boot sweep started ({len(self._sweep_stops)} stops)."

    def start_walk_test(self, state, operator_height_m: Optional[float] = None) -> Tuple[bool, str]:
        """
        Safely disarms turret (OFF + TRIGGER 0 + clear_motion + level tilt=0) and begins collecting
        5'9" (1.7526 m) operator PERSON detections to solve height & ground slope.
        """
        h_m = float(operator_height_m) if operator_height_m is not None else self.data.operator_height_m
        if not (1.20 <= h_m <= 2.30):
            return False, "Operator height must be between 1.20m and 2.30m."

        # Safety first: disarm turret, force trigger OFF, clear motion, and level to tilt=0
        state.set_turret_mode("OFF")
        state.clear_primary_target()
        state.target_filter.reset()
        state.command_bus.request_trigger(0)
        state.command_bus.clear_motion()

        with self._lock:
            self._sweep_state = self._idle_sweep_state()
            self._walk_active = True
            self._walk_start_mono = time.monotonic()
            self._walk_operator_height_m = h_m
            self._walk_inv_z = []
            self._walk_tan_dep = []
            self._walk_last_sample_mono = 0.0
            self.data.operator_height_m = h_m

        # Level turret to tilt=0 at current pan (not dropped by _halt_pending)
        cur_pan, _, _, _ = state.get_instantaneous_telemetry()
        state.command_bus.request_setpoint(cur_pan, 0)
        state.set_alert(f"WALK-TEST ACTIVE (H={h_m:.3f}m): Walk 5-25m out & back", duration=6.0)
        log.info(f"[SITE-CAL] Walk-test started (operator_height={h_m:.4f}m / {h_m * 39.3701:.1f}in). Turret disarmed.")
        return True, f"Walk-test started for {h_m:.4f}m operator. Walk out 5-25m into the yard."

    def finish_walk_test(self, state=None) -> Tuple[bool, str]:
        with self._lock:
            if not self._walk_active:
                return False, "No walk-test is currently active."
            self._walk_active = False
            n = len(self._walk_inv_z)
            inv_z_fit = list(self._walk_inv_z)
            tan_dep_fit = list(self._walk_tan_dep)
            weights_fit = [
                max(0.75, min(2.2, math.sqrt((1.0 / max(1e-3, u)) / 10.0)))
                for u in inv_z_fit
            ]
            if self.data.landmark_pin and self.data.landmark_pin.get("range_m", 0.0) >= 5.0:
                inv_z_fit.append(1.0 / float(self.data.landmark_pin["range_m"]))
                tan_dep_fit.append(float(self.data.landmark_pin["tan_dep"]))
                weights_fit.append(4.0)
            fit = fit_ground_plane_huber(
                inv_z_fit,
                tan_dep_fit,
                min_samples=self.WALK_TEST_MIN_SAMPLES,
                min_depth_span_m=self.WALK_TEST_MIN_DEPTH_SPAN_M,
                sample_weights=weights_fit,
            )
            if fit is None:
                depths = [1.0 / u for u in self._walk_inv_z if u > 0.01]
                span = (max(depths) - min(depths)) if len(depths) >= 2 else 0.0
                msg = (
                    f"Walk-test incomplete ({n} pts, {span:.1f}m span; need >= "
                    f"{self.WALK_TEST_MIN_SAMPLES} pts and >= {self.WALK_TEST_MIN_DEPTH_SPAN_M:.1f}m span)."
                )
                log.warning(f"[SITE-CAL] {msg}")
                if state is not None:
                    state.set_alert(msg, duration=5.0)
                return False, msg

            height_m, slope_mrad, rms_mrad = fit
            self.data.camera_mount_height_m = height_m
            self.data.ground_slope_mrad = slope_mrad
            self.data.metric_source = "WALK_TEST"
            self.data.walk_test_samples = n
            self.data.walk_test_residual_mrad = rms_mrad
            self._save_unlocked()

        msg = (
            f"SITE CAL LOCKED: H={height_m:.2f}m | Slope={slope_mrad:+.1f}mrad "
            f"(n={n}, rms={rms_mrad:.1f}mrad)"
        )
        log.info(f"[SITE-CAL] {msg}")
        if state is not None:
            state.set_alert(msg, duration=6.0)
        return True, msg

    def set_landmark_pin(
        self,
        x_720: float,
        y_720: float,
        tilt_mrad: float,
        range_m: float,
        pan_mrad: float = 0.0,
        state=None,
    ) -> Tuple[bool, str]:
        """
        Anchors ground_slope_mrad using a single operator-clicked ground-contact
        landmark at a known distance (optimal: 35-45 yards / 32-41 m). Works at
        any site without assuming a specific object type.
        """
        cam, optics = self.cfg.camera, self.cfg.optics
        r_m = float(range_m)
        if not (5.0 <= r_m <= 150.0):
            return False, "Landmark distance must be between 5 m (16 ft) and 150 m (164 yd)."
        if not (0.0 <= float(x_720) <= float(cam.frame_width) and 0.0 <= float(y_720) <= float(cam.frame_height)):
            return False, "Landmark pixel coordinates are out of frame bounds."

        with self._lock:
            roll_mrad = float(self.data.roll_mrad)
            h_cam = (
                float(self.data.camera_mount_height_m)
                if self.data.camera_mount_height_m is not None
                else float(optics.camera_mount_height_m)
            )

        roll_dy = (float(x_720) - cam.optical_center[0]) * math.tan(roll_mrad / 1000.0) if abs(roll_mrad) > 1e-4 else 0.0
        alpha = float(tilt_mrad) / 1000.0
        dep_pin = math.atan2((float(y_720) - roll_dy) - cam.optical_center[1], optics.focal_length_px) - alpha
        tan_dep = math.tan(dep_pin)
        tan_slope = tan_dep - (h_cam / r_m)
        slope_mrad = math.atan(tan_slope) * 1000.0
        if abs(slope_mrad) > 250.0:
            return False, f"Landmark implies unrealistic slope ({slope_mrad:+.1f} mrad); check distance or click ground base."

        pin_record = {
            "x_720": round(float(x_720), 1),
            "y_720": round(float(y_720), 1),
            "pan_mrad": round(float(pan_mrad), 1),
            "tilt_mrad": round(float(tilt_mrad), 1),
            "range_m": round(r_m, 2),
            "tan_dep": round(tan_dep, 6),
        }

        with self._lock:
            self.data.landmark_pin = pin_record
            self.data.ground_slope_mrad = slope_mrad
            if self.data.camera_mount_height_m is None:
                self.data.camera_mount_height_m = h_cam
            if self.data.metric_source == "UNSET":
                self.data.metric_source = "LANDMARK_PIN"
            self._save_unlocked()

        msg = f"LANDMARK PINNED ({r_m:.1f}m / {r_m / 0.9144:.1f}yd): Slope locked to {slope_mrad:+.1f} mrad (H={h_cam:.2f}m)"
        log.info(f"[SITE-CAL] {msg}")
        if state is not None:
            state.set_alert(msg, duration=5.0)
        return True, msg

    def clear_landmark_pin(self, state=None) -> Tuple[bool, str]:
        with self._lock:
            had_pin = self.data.landmark_pin is not None
            self.data.landmark_pin = None
            if self.data.metric_source == "LANDMARK_PIN":
                self.data.metric_source = "UNSET"
                self.data.camera_mount_height_m = None
                self.data.ground_slope_mrad = None
            self._save_unlocked()
        msg = "Landmark range pin cleared." if had_pin else "No landmark pin was set."
        if state is not None and had_pin:
            state.set_alert("LANDMARK PIN CLEARED", duration=3.0)
        return True, msg

    # --- Interactive Shoot & Stand Ballistic + Site Calibration ---

    def _plan_ballistic_stops_unlocked(
        self,
        pan_mrad: float,
        target_ranges_m: Optional[List[float]] = None,
        h_override: Optional[float] = None,
        slope_override: Optional[float] = None,
        trim_override: Optional[float] = None,
    ) -> Tuple[List[int], List[float]]:
        """
        Computes site-specific elevation stops (cmd_tilt_mrad) targeting physical
        ground distances, automatically capped inside the scanned treeline edge.
        """
        optics = self.cfg.optics
        ctrl = self.cfg.control
        h_cam = (
            float(h_override)
            if h_override is not None
            else (
                float(self.data.camera_mount_height_m)
                if self.data.camera_mount_height_m is not None
                else float(optics.camera_mount_height_m)
            )
        )
        slope_mrad = (
            float(slope_override)
            if slope_override is not None
            else (
                float(self.data.ground_slope_mrad)
                if self.data.ground_slope_mrad is not None
                else float(optics.ground_slope_mrad)
            )
        )
        if (
            self.data.ballistics_source == "IMPACT_CAL"
            and self.data.muzzle_velocity_m_s is not None
            and self.data.drag_k is not None
        ):
            v0 = float(self.data.muzzle_velocity_m_s)
            dk = float(self.data.drag_k)
            trim = (
                float(self.data.tilt_calibration_trim_mrad)
                if self.data.tilt_calibration_trim_mrad is not None
                else float(optics.tilt_calibration_trim_mrad)
            )
        else:
            v0 = float(self.cfg.ballistics.muzzle_velocity_m_s)
            dk = float(self.cfg.ballistics.drag_k)
            trim = float(optics.tilt_calibration_trim_mrad)

        if trim_override is not None:
            trim = float(trim_override)

        min_r = max(6.0, float(optics.min_valid_range_m) + 3.0)
        max_r = float(optics.max_engage_range_m)

        yt = _interpolate_pan_profile(self.data.yard_top_profile, float(pan_mrad))
        if yt is not None and (yt - slope_mrad) > 10.0:
            r_edge = h_cam / math.sin(min(1.2, (yt - slope_mrad) / 1000.0))
            max_r = min(max_r, 0.90 * r_edge)
        max_r = max(min_r + 6.0, max_r)

        if target_ranges_m is not None and len(target_ranges_m) >= self.BALLISTIC_MIN_SHOTS:
            ranges = [round(float(np.clip(r, min_r, max_r)), 1) for r in target_ranges_m]
        else:
            defaults = list(self.BALLISTIC_DEFAULT_TARGET_RANGES_M)
            if max_r < defaults[-1] - 1.0:
                start_r = min(defaults[0], max(min_r, 0.30 * max_r))
                ranges = [round(float(r) * 2.0) / 2.0 for r in np.linspace(start_r, max_r, len(defaults))]
            else:
                ranges = [round(float(min(r, max_r)), 1) for r in defaults]

        angles: List[int] = []
        for r_m in ranges:
            ang = solve_tilt_for_ground_range_mrad(
                r_m,
                v0_m_s=v0,
                drag_k=dk,
                tilt_trim_mrad=trim,
                camera_mount_height_m=h_cam,
                ground_slope_mrad=slope_mrad,
                gravity_m_s2=self.cfg.ballistics.gravity_m_s2,
                tilt_min_mrad=ctrl.tilt_min_mrad,
                tilt_max_mrad=ctrl.tilt_max_mrad,
            )
            if angles and ang < angles[-1] + 10:
                ang = min(ctrl.tilt_max_mrad, angles[-1] + 10)
            angles.append(int(ang))
        return angles, ranges

    def _replan_remaining_stops_unlocked(self, last_shot: Dict[str, float]):
        """
        Adaptively refines remaining elevation stops using live walking samples and
        the observed impact range of the latest shot, so uncalibrated sites (e.g.
        high porch vs. low sawhorse) still land Stops 2-4 cleanly inside the yard.
        """
        if self._bal_custom_angles or self._bal_idx >= len(self._bal_target_ranges_m):
            return
        rem_ranges = self._bal_target_ranges_m[self._bal_idx:]
        if not rem_ranges:
            return

        optics = self.cfg.optics
        h_est = (
            float(self.data.camera_mount_height_m)
            if self.data.camera_mount_height_m is not None
            else float(optics.camera_mount_height_m)
        )
        slope_est = (
            float(self.data.ground_slope_mrad)
            if self.data.ground_slope_mrad is not None
            else float(optics.ground_slope_mrad)
        )

        # Refine (h_est, slope_est) if enough walk + shot samples are already available
        inv_z_try = list(self._bal_walk_inv_z)
        tan_dep_try = list(self._bal_walk_tan_dep)
        for s in self._bal_shots:
            if s.get("has_feet_obs", 1.0) >= 0.5 and "tan_dep" in s:
                if "measured_range_m" in s and float(s["measured_range_m"]) >= 3.0:
                    inv_z_try.append(1.0 / float(s["measured_range_m"]))
                    tan_dep_try.append(float(s["tan_dep"]))
                elif "inv_z" in s:
                    inv_z_try.append(float(s["inv_z"]))
                    tan_dep_try.append(float(s["tan_dep"]))
        fit_try = fit_ground_plane_huber(
            inv_z_try,
            tan_dep_try,
            min_samples=max(4, self.WALK_TEST_MIN_SAMPLES // 2),
            min_depth_span_m=3.0,
        )
        if fit_try is not None:
            h_est, slope_est, _ = fit_try

        # Estimate effective tilt trim offset from the observed impact range
        r_obs = float(last_shot.get("measured_range_m", last_shot.get("stadia_range_m", 0.0)))
        cmd_obs = float(last_shot.get("cmd_tilt_mrad", 0.0))
        trim_est = None
        if r_obs >= 3.0:
            v0 = (
                float(self.data.muzzle_velocity_m_s)
                if (self.data.ballistics_source == "IMPACT_CAL" and self.data.muzzle_velocity_m_s is not None)
                else float(self.cfg.ballistics.muzzle_velocity_m_s)
            )
            dk = (
                float(self.data.drag_k)
                if (self.data.ballistics_source == "IMPACT_CAL" and self.data.drag_k is not None)
                else float(self.cfg.ballistics.drag_k)
            )
            base_trim = (
                float(self.data.tilt_calibration_trim_mrad)
                if (self.data.ballistics_source == "IMPACT_CAL" and self.data.tilt_calibration_trim_mrad is not None)
                else float(optics.tilt_calibration_trim_mrad)
            )
            pred_cmd = solve_tilt_for_ground_range_mrad(
                r_obs,
                v0_m_s=v0,
                drag_k=dk,
                tilt_trim_mrad=base_trim,
                camera_mount_height_m=h_est,
                ground_slope_mrad=slope_est,
                gravity_m_s2=self.cfg.ballistics.gravity_m_s2,
                tilt_min_mrad=self.cfg.control.tilt_min_mrad,
                tilt_max_mrad=self.cfg.control.tilt_max_mrad,
            )
            trim_delta = float(np.clip(cmd_obs - pred_cmd, -120.0, 120.0))
            trim_est = float(np.clip(base_trim + trim_delta, -120.0, 120.0))

        new_rem_angles, new_rem_ranges = self._plan_ballistic_stops_unlocked(
            pan_mrad=float(self._bal_pan_mrad),
            target_ranges_m=rem_ranges,
            h_override=h_est,
            slope_override=slope_est,
            trim_override=trim_est,
        )
        # Ensure next stop is strictly higher than the previous shot's angle
        prev_ang = int(round(cmd_obs))
        for i in range(len(new_rem_angles)):
            min_ang = (prev_ang + 10) if i == 0 else (new_rem_angles[i - 1] + 10)
            if new_rem_angles[i] < min_ang:
                new_rem_angles[i] = min(self.cfg.control.tilt_max_mrad, min_ang)
        self._bal_angles[self._bal_idx:] = new_rem_angles
        self._bal_target_ranges_m[self._bal_idx:] = new_rem_ranges

    def start_ballistic_cal(
        self,
        state,
        operator_height_m: Optional[float] = None,
        angles_mrad: Optional[List[int]] = None,
        target_ranges_m: Optional[List[float]] = None,
    ) -> Tuple[bool, str]:
        """
        Starts the Shoot & Stand on Impact calibration workflow, solving site height,
        ground slope, muzzle velocity, drag_k, and tilt_calibration_trim_mrad in one pass.
        Automatically computes site-specific elevation stops from target ground ranges
        unless explicit angles_mrad are supplied.
        """
        h_m = float(operator_height_m) if operator_height_m is not None else self.data.operator_height_m
        if not (1.20 <= h_m <= 2.30):
            return False, "Operator height must be between 1.20m and 2.30m."
        if not state.is_serial_connected():
            return False, "ESP32 is disconnected; connect turret before starting Impact Calibration."

        # Safety first: disarm turret, force trigger OFF, clear motion
        state.set_turret_mode("OFF")
        state.clear_primary_target()
        state.target_filter.reset()
        state.command_bus.request_trigger(0)
        state.command_bus.clear_motion()

        cur_pan, _, _, _ = state.get_instantaneous_telemetry()
        now = time.monotonic()

        with self._lock:
            if angles_mrad:
                clean_angles = [
                    max(self.cfg.control.tilt_min_mrad, min(self.cfg.control.tilt_max_mrad, int(round(a))))
                    for a in angles_mrad
                ]
                if len(clean_angles) < self.BALLISTIC_MIN_SHOTS:
                    return False, f"Need at least {self.BALLISTIC_MIN_SHOTS} elevation angles."
                planned_ranges: List[float] = []
                custom_angles = True
            else:
                clean_angles, planned_ranges = self._plan_ballistic_stops_unlocked(
                    pan_mrad=float(cur_pan), target_ranges_m=target_ranges_m
                )
                custom_angles = False

            first_tilt = clean_angles[0]
            self._walk_active = False
            self._sweep_state = self._idle_sweep_state()
            self._bal_active = True
            self._bal_state = "AIMING"
            self._bal_pan_mrad = int(cur_pan)
            self._bal_angles = clean_angles
            self._bal_target_ranges_m = planned_ranges
            self._bal_custom_angles = custom_angles
            self._bal_idx = 0
            self._bal_operator_height_m = h_m
            self._bal_cmd_mono = now
            self._bal_fire_until_mono = 0.0
            self._bal_last_veto_mono = now  # Require 2s clear view before first shot
            self._bal_fired_tilt_mrad = float(first_tilt)
            self._bal_shots = []
            self._bal_walk_inv_z = []
            self._bal_walk_tan_dep = []
            self._bal_last_walk_mono = 0.0
            self._bal_impact_window = []
            self.data.operator_height_m = h_m

        state.command_bus.request_setpoint(int(cur_pan), int(first_tilt))
        state.set_alert(f"IMPACT CAL STARTED ({len(clean_angles)} stops): Clear range before firing", duration=5.0)
        log.info(
            f"[BALLISTIC-CAL] Started at pan={cur_pan:+d} mrad, angles={clean_angles}, "
            f"target_ranges_m={planned_ranges}, op_h={h_m:.3f}m"
        )
        return True, f"Impact Calibration started ({len(clean_angles)} site-adjusted stops). Ensure range is clear, then tap Fire Shot."

    def fire_ballistic_shot(self, state, rounds: int = 1) -> Tuple[bool, str]:
        """Fires a single test round at the current calibration angle if range is verified clear."""
        now = time.monotonic()
        if not state.is_serial_connected():
            return False, "ESP32 disconnected."

        with self._lock:
            if not self._bal_active:
                return False, "Impact calibration is not active."
            if self._bal_state != "READY_TO_FIRE":
                return False, f"Turret is not ready to fire (state: {self._bal_state})."
            if (now - self._bal_last_veto_mono) < self.BALLISTIC_RANGE_CLEAR_SEC:
                return False, "RANGE NOT CLEAR: Person or vehicle detected within the last 2 seconds."
            cur_pan, cur_tilt, hw_moving, _ = state.get_instantaneous_telemetry()
            if hw_moving:
                return False, "Wait for turret to finish moving before firing."
            self._bal_fired_tilt_mrad = float(cur_tilt)
            # Single-round pulse (80 ms within 250 ms solenoid cycle)
            pulse_len = 0.080
            self._bal_state = "FIRING"
            self._bal_fire_until_mono = now + pulse_len + 0.30
            self._bal_impact_window = []

        state.command_bus.request_trigger(1, pulse_len=pulse_len, timestamp_mono=now)
        log.warning(
            f"[BALLISTIC-CAL] Firing 1 round at tilt={cur_tilt:+d} mrad (pan={cur_pan:+d} mrad)."
        )
        return True, f"Fired 1 round at {cur_tilt:+d} mrad. Disarming — walk to impact site (or tap Fire Again if missed)."

    def refire_ballistic_shot(self, state) -> Tuple[bool, str]:
        """
        Re-aims the turret at the current calibration elevation stop without advancing
        or recording a shot, so the operator can fire another round if the impact was
        hard to locate. Re-arms the mandatory 2-second clear-range safety lockout.
        """
        if not state.is_serial_connected():
            return False, "ESP32 disconnected."

        now = time.monotonic()
        with self._lock:
            if not self._bal_active or self._bal_state != "WALK_TO_IMPACT":
                return False, "Fire Again is only available while waiting to mark an impact."
            if self._bal_idx >= len(self._bal_angles):
                return False, "No active elevation stop to re-fire."
            cur_tilt = self._bal_angles[self._bal_idx]
            pan_mrad = self._bal_pan_mrad
            self._bal_impact_window = []
            self._bal_state = "AIMING"
            self._bal_cmd_mono = now
            self._bal_last_veto_mono = now  # Enforce 2s clear range before re-firing

        state.command_bus.request_trigger(0)
        state.command_bus.request_setpoint(pan_mrad, cur_tilt)
        msg = f"Re-aiming at {cur_tilt:+d} mrad. Clear the yard to fire another round."
        log.info(f"[BALLISTIC-CAL] {msg}")
        state.set_alert(msg, duration=4.0)
        return True, msg

    def mark_ballistic_impact(self, state, actual_range_m: Optional[float] = None) -> Tuple[bool, str]:
        """
        Locks the impact site for the last fired shot.
        - If actual_range_m is provided (e.g. from a laser rangefinder at the impact
          site), it is used as ground-truth slant range for both the 2D ballistic fit
          and the site ground-plane / landmark-pin anchor.
        - Otherwise, requires >= 2 recent standing-person detections to estimate range
          and feet depression automatically.
        """
        meas_r: Optional[float] = None
        if actual_range_m is not None:
            meas_r = float(actual_range_m)
            if not (3.0 <= meas_r <= 150.0):
                return False, "Measured range must be between 3 m (10 ft) and 150 m (164 yd)."

        now = time.monotonic()
        with self._lock:
            if not self._bal_active or self._bal_state != "WALK_TO_IMPACT":
                return False, "Not waiting for an impact mark."
            recent = [s for s in self._bal_impact_window if (now - s[0]) <= self.BALLISTIC_IMPACT_MAX_AGE_SEC]
            if meas_r is None and len(recent) < 2:
                return False, "Stand upright in view on the impact site for 1–2 seconds, or enter a measured range."

            shot_rec: Dict[str, float] = {
                "cmd_tilt_mrad": round(float(self._bal_fired_tilt_mrad), 1),
                "samples": float(len(recent)),
            }
            if recent:
                med_x = float(np.median([s[1] for s in recent]))
                med_y = float(np.median([s[2] for s in recent]))
                med_inv_z = float(np.median([s[3] for s in recent]))
                med_tan_dep = float(np.median([s[4] for s in recent]))
                med_lat_mrad = float(np.median([s[5] for s in recent]))
                stadia_r = 1.0 / max(1e-3, med_inv_z)
                shot_rec.update({
                    "x_feet_720": round(med_x, 1),
                    "y_feet_720": round(med_y, 1),
                    "inv_z": round(med_inv_z, 6),
                    "stadia_range_m": round(stadia_r, 2),
                    "tan_dep": round(med_tan_dep, 6),
                    "lateral_mrad": round(med_lat_mrad, 1),
                    "has_feet_obs": 1.0,
                })
            else:
                stadia_r = float(meas_r)
                shot_rec.update({
                    "stadia_range_m": round(stadia_r, 2),
                    "lateral_mrad": 0.0,
                    "has_feet_obs": 0.0,
                })

            if meas_r is not None:
                shot_rec["measured_range_m"] = round(meas_r, 2)
                disp_r = meas_r
                r_tag = "measured"
            else:
                disp_r = stadia_r
                r_tag = "auto"
            self._bal_shots.append(shot_rec)
            self._bal_idx += 1
            self._bal_impact_window = []
            done_all = self._bal_idx >= len(self._bal_angles)
            if not done_all:
                self._replan_remaining_stops_unlocked(shot_rec)
            next_tilt = self._bal_angles[self._bal_idx] if not done_all else 0
            pan_mrad = self._bal_pan_mrad
            if not done_all:
                self._bal_state = "AIMING"
                self._bal_cmd_mono = now
                self._bal_last_veto_mono = now  # Keep locked until operator walks back clear

        if done_all:
            return self.finish_ballistic_cal(state)

        state.command_bus.request_trigger(0)
        state.command_bus.request_setpoint(pan_mrad, next_tilt)
        msg = (
            f"Impact #{len(self._bal_shots)} marked ({disp_r / 0.9144:.1f} yd / {disp_r:.1f} m, {r_tag}). "
            f"Walk back clear of yard for next stop ({next_tilt:+d} mrad)."
        )
        log.info(f"[BALLISTIC-CAL] {msg}")
        state.set_alert(msg, duration=4.5)
        return True, msg

    def skip_ballistic_angle(self, state) -> Tuple[bool, str]:
        """Skips the current elevation angle and advances to the next stop (or solves if done)."""
        now = time.monotonic()
        with self._lock:
            if not self._bal_active:
                return False, "Impact calibration is not active."
            self._bal_idx += 1
            self._bal_impact_window = []
            done_all = self._bal_idx >= len(self._bal_angles)
            next_tilt = self._bal_angles[self._bal_idx] if not done_all else 0
            pan_mrad = self._bal_pan_mrad
            if not done_all:
                self._bal_state = "AIMING"
                self._bal_cmd_mono = now
                self._bal_last_veto_mono = now

        state.command_bus.request_trigger(0)
        if done_all:
            return self.finish_ballistic_cal(state)
        state.command_bus.request_setpoint(pan_mrad, next_tilt)
        return True, f"Skipped to next elevation stop ({next_tilt:+d} mrad)."

    def finish_ballistic_cal(self, state=None) -> Tuple[bool, str]:
        """Solves site height + ground slope (from walk samples) and 2D drag ballistics (from impacts)."""
        with self._lock:
            if not self._bal_active:
                return False, "Impact calibration is not active."
            self._bal_active = False
            self._bal_state = "IDLE"
            shots = list(self._bal_shots)
            walk_inv_z = list(self._bal_walk_inv_z)
            walk_tan_dep = list(self._bal_walk_tan_dep)
            pin = dict(self.data.landmark_pin) if self.data.landmark_pin else None
            pan_home = self._bal_pan_mrad

        if state is not None:
            state.command_bus.request_trigger(0)
            state.command_bus.request_setpoint(pan_home, 0)

        if len(shots) < self.BALLISTIC_MIN_SHOTS:
            msg = f"Impact calibration needs at least {self.BALLISTIC_MIN_SHOTS} marked impacts (got {len(shots)})."
            log.warning(f"[BALLISTIC-CAL] {msg}")
            if state is not None:
                state.set_alert(msg, duration=4.5)
            return False, msg

        # Step 1: Solve/refresh site height & ground slope from walking samples + impact points.
        # Any impact with an operator-entered measured_range_m gets exact 1/R and 4.0x anchor weight.
        inv_z_fit: List[float] = list(walk_inv_z)
        tan_dep_fit: List[float] = list(walk_tan_dep)
        weights_fit: List[float] = [
            max(0.75, min(2.2, math.sqrt((1.0 / max(1e-3, u)) / 10.0)))
            for u in walk_inv_z
        ]

        meas_inv_z: List[float] = []
        meas_tan_dep: List[float] = []
        farthest_meas_shot: Optional[Dict[str, float]] = None

        for s in shots:
            if s.get("has_feet_obs", 1.0) < 0.5 or "tan_dep" not in s:
                continue
            t_dep = float(s["tan_dep"])
            if "measured_range_m" in s and float(s["measured_range_m"]) >= 3.0:
                rm = float(s["measured_range_m"])
                u_m = 1.0 / rm
                inv_z_fit.append(u_m)
                tan_dep_fit.append(t_dep)
                weights_fit.append(4.0)
                meas_inv_z.append(u_m)
                meas_tan_dep.append(t_dep)
                if rm >= 5.0 and (farthest_meas_shot is None or rm > float(farthest_meas_shot["measured_range_m"])):
                    farthest_meas_shot = s
            elif "inv_z" in s:
                u_s = float(s["inv_z"])
                inv_z_fit.append(u_s)
                tan_dep_fit.append(t_dep)
                weights_fit.append(max(0.75, min(2.2, math.sqrt((1.0 / max(1e-3, u_s)) / 10.0))))

        if pin and pin.get("range_m", 0.0) >= 5.0:
            inv_z_fit.append(1.0 / float(pin["range_m"]))
            tan_dep_fit.append(float(pin["tan_dep"]))
            weights_fit.append(4.0)

        site_fit = fit_ground_plane_huber(
            inv_z_fit,
            tan_dep_fit,
            min_samples=self.WALK_TEST_MIN_SAMPLES,
            min_depth_span_m=self.WALK_TEST_MIN_DEPTH_SPAN_M,
            sample_weights=weights_fit,
        )
        # Fallback when operator entered >= 2 ground-truth measured ranges with feet visible
        # (even if few walking frames were captured along the way)
        if site_fit is None and len(meas_inv_z) >= 2:
            site_fit = fit_ground_plane_huber(
                meas_inv_z,
                meas_tan_dep,
                min_samples=2,
                min_depth_span_m=self.WALK_TEST_MIN_DEPTH_SPAN_M,
                weight_by_depth=False,
            )

        with self._lock:
            if site_fit is not None:
                h_cam, slope_mrad, site_rms = site_fit
                self.data.camera_mount_height_m = h_cam
                self.data.ground_slope_mrad = slope_mrad
                self.data.metric_source = "WALK_TEST"
                self.data.walk_test_samples = len(inv_z_fit)
                self.data.walk_test_residual_mrad = site_rms
            else:
                h_cam = (
                    float(self.data.camera_mount_height_m)
                    if self.data.camera_mount_height_m is not None
                    else float(self.cfg.optics.camera_mount_height_m)
                )
                slope_mrad = (
                    float(self.data.ground_slope_mrad)
                    if self.data.ground_slope_mrad is not None
                    else float(self.cfg.optics.ground_slope_mrad)
                )
                # If only a single measured impact was provided with no full walk fit, still lock slope
                if farthest_meas_shot is not None:
                    rm_single = float(farthest_meas_shot["measured_range_m"])
                    slope_try = math.atan(float(farthest_meas_shot["tan_dep"]) - (h_cam / rm_single)) * 1000.0
                    if abs(slope_try) <= 250.0:
                        slope_mrad = slope_try
                        self.data.ground_slope_mrad = slope_mrad
                        if self.data.camera_mount_height_m is None:
                            self.data.camera_mount_height_m = h_cam
                        if self.data.metric_source == "UNSET":
                            self.data.metric_source = "LANDMARK_PIN"

            # Auto-populate landmark_pin from the farthest measured impact (covers Pin Range automatically)
            if farthest_meas_shot is not None:
                self.data.landmark_pin = {
                    "x_720": round(float(farthest_meas_shot.get("x_feet_720", self.cfg.camera.optical_center[0])), 1),
                    "y_720": round(float(farthest_meas_shot.get("y_feet_720", self.cfg.camera.optical_center[1])), 1),
                    "pan_mrad": round(float(pan_home), 1),
                    "tilt_mrad": 0.0,
                    "range_m": round(float(farthest_meas_shot["measured_range_m"]), 2),
                    "tan_dep": round(float(farthest_meas_shot["tan_dep"]), 6),
                }

        # Step 2: Resolve slant range for each impact shot (measured ground-truth wins over fusion)
        fit_pairs: List[Tuple[float, float]] = []
        enriched_shots: List[Dict[str, float]] = []
        for s in shots:
            if "measured_range_m" in s and float(s["measured_range_m"]) >= 3.0:
                r_use = float(s["measured_range_m"])
            else:
                stadia_r = float(s["stadia_range_m"])
                if s.get("has_feet_obs", 1.0) >= 0.5 and "tan_dep" in s:
                    dep_rad = math.atan(float(s["tan_dep"]))
                    net_dep_rad = dep_rad - (slope_mrad / 1000.0)
                    if net_dep_rad >= 0.025:
                        r_gnd = h_cam / math.sin(net_dep_rad)
                        rel_sigma_gnd = 0.015 / net_dep_rad
                        rel_sigma_stadia = 0.18
                        vg = rel_sigma_gnd * rel_sigma_gnd
                        vs = rel_sigma_stadia * rel_sigma_stadia
                        w_gnd = vs / (vg + vs)
                        r_use = (w_gnd * r_gnd) + ((1.0 - w_gnd) * stadia_r)
                    else:
                        r_use = stadia_r
                else:
                    r_use = stadia_r
            r_use = float(np.clip(r_use, 3.0, 120.0))
            fit_pairs.append((float(s["cmd_tilt_mrad"]), r_use))
            rec = dict(s)
            rec["fused_range_m"] = round(r_use, 2)
            enriched_shots.append(rec)

        # Step 3: Solve 2D quadratic-drag ballistics
        bal_fit = fit_ballistics_2d(
            fit_pairs,
            camera_mount_height_m=h_cam,
            ground_slope_mrad=slope_mrad,
            gravity_m_s2=self.cfg.ballistics.gravity_m_s2,
        )
        if bal_fit is None:
            msg = "Ballistic solver failed to converge; check marked impact positions."
            log.warning(f"[BALLISTIC-CAL] {msg}")
            if state is not None:
                state.set_alert(msg, duration=5.0)
            return False, msg

        v0_fit, dk_fit, trim_fit, rms_m = bal_fit
        pan_off = float(np.median([s["lateral_mrad"] for s in shots]))

        with self._lock:
            self.data.ballistics_source = "IMPACT_CAL"
            self.data.muzzle_velocity_m_s = v0_fit
            self.data.drag_k = dk_fit
            self.data.tilt_calibration_trim_mrad = trim_fit
            self.data.pan_offset_mrad = pan_off
            self.data.ballistic_rms_m = rms_m
            self.data.ballistic_shots = enriched_shots
            self._save_unlocked()

        site_tag = f"H={h_cam:.2f}m Slope={slope_mrad:+.1f}mrad"
        msg = (
            f"BALLISTICS LOCKED: v0={v0_fit:.1f}m/s ({v0_fit * 3.28084:.0f}fps) | "
            f"k={dk_fit:.4f} | Trim={trim_fit:+.1f}mrad | RMS={rms_m:.2f}m | {site_tag}"
        )
        log.info(f"[BALLISTIC-CAL] {msg}")
        if state is not None:
            state.set_alert(msg, duration=7.0)
        return True, msg

    def step_ballistic_cal(
        self,
        pan_cap: int,
        tilt_cap: int,
        hw_moving: bool,
        state,
        mono_now: float,
    ):
        """Advances the Shoot & Stand ballistic calibration state machine on Core 0."""
        with self._lock:
            if not self._bal_active:
                return
            b_state = self._bal_state
            target_tilt = self._bal_angles[self._bal_idx] if self._bal_idx < len(self._bal_angles) else 0
            pan_mrad = self._bal_pan_mrad
            fire_until = self._bal_fire_until_mono
            cmd_mono = self._bal_cmd_mono

        if not state.is_serial_connected():
            self.cancel_calibration(state)
            return

        if b_state == "AIMING":
            at_angle = (abs(tilt_cap - target_tilt) <= 8) and (not hw_moving)
            if at_angle or ((mono_now - cmd_mono) > 4.0 and not hw_moving):
                with self._lock:
                    if self._bal_active and self._bal_state == "AIMING":
                        self._bal_state = "READY_TO_FIRE"
        elif b_state == "FIRING":
            if mono_now >= fire_until:
                # Hard disarm immediately after shot pulse and level to tilt=0 for clear yard view
                state.command_bus.request_trigger(0)
                state.command_bus.request_setpoint(pan_mrad, 0)
                with self._lock:
                    if self._bal_active and self._bal_state == "FIRING":
                        self._bal_state = "WALK_TO_IMPACT"
                        self._bal_impact_window = []

    def ingest_ballistic_detections(
        self,
        veto_boxes: List[dict],
        tilt_at_cap: float,
        eff_capture_mono: float,
    ):
        """
        Tracks range-clear safety (any person/vehicle blocks firing for 2s) and
        accumulates standing-person samples for both site ground-plane fitting and
        live impact marking.
        """
        with self._lock:
            if not self._bal_active:
                return
            op_h = self._bal_operator_height_m
            roll_mrad = self.data.roll_mrad
            b_state = self._bal_state
            last_walk_ts = self._bal_last_walk_mono

        now = time.monotonic()
        if veto_boxes:
            with self._lock:
                self._bal_last_veto_mono = now

        if b_state != "WALK_TO_IMPACT":
            return

        cam, optics = self.cfg.camera, self.cfg.optics
        standing_persons = []
        for v in veto_boxes:
            if str(v.get("class", "")).upper() != "PERSON" or float(v.get("score", 0.0)) < 0.45:
                continue
            bx1, by1, bx2, by2 = v["box"]
            bw = float(bx2 - bx1)
            bh = float(by2 - by1)
            if by1 < 10 or by2 > (cam.frame_height - 10):
                continue
            if bh < 16.0 or bw < 6.0 or (bh / bw) < 1.30:
                continue
            standing_persons.append((bx1, by1, bx2, by2))

        if len(standing_persons) != 1:
            return

        bx1, by1, bx2, by2 = standing_persons[0]
        bh_raw = float(by2 - by1)
        pad_px = min(self.WALK_TEST_BOX_PAD_PX, 0.04 * bh_raw)
        by1_eff = float(by1) + pad_px
        by2_eff = float(by2) - pad_px

        xc = 0.5 * float(bx1 + bx2)
        roll_dy = (xc - cam.optical_center[0]) * math.tan(roll_mrad / 1000.0) if abs(roll_mrad) > 1e-4 else 0.0
        alpha = float(tilt_at_cap) / 1000.0
        dep_f = math.atan2((by2_eff - roll_dy) - cam.optical_center[1], optics.focal_length_px) - alpha
        dep_h = math.atan2((by1_eff - roll_dy) - cam.optical_center[1], optics.focal_length_px) - alpha

        inv_z = (math.tan(dep_f) - math.tan(dep_h)) / op_h
        if not (0.014 <= inv_z <= 0.35):  # ~2.8m to 70m
            return

        # Lateral offset relative to bore centerline (parallax-compensated)
        r_est = 1.0 / inv_z
        p_pan = (-optics.camera_offset_x_mm / (r_est * 1000.0)) * 1000.0
        lat_mrad = math.atan2(-(xc - cam.optical_center[0]), optics.focal_length_px) * 1000.0 + p_pan

        with self._lock:
            if not self._bal_active or self._bal_state != "WALK_TO_IMPACT":
                return
            self._bal_impact_window.append((now, xc, by2_eff, float(inv_z), float(math.tan(dep_f)), float(lat_mrad)))
            if len(self._bal_impact_window) > self.BALLISTIC_IMPACT_WINDOW_MAX:
                self._bal_impact_window.pop(0)
            if eff_capture_mono > last_walk_ts + 0.15:
                self._bal_walk_inv_z.append(float(inv_z))
                self._bal_walk_tan_dep.append(float(math.tan(dep_f)))
                self._bal_last_walk_mono = eff_capture_mono

    # --- Appearance-Verified Static Trunk Filter (Hybrid Multi-Patch Bank + Gradual-Drift Refresh) ---

    def _box_to_world_angles(self, box_xyxy, pan_at_cap: float, tilt_at_cap: float) -> Tuple[float, float, float, float]:
        """Converts a canonical 1280x720 box into (world_pan, world_tilt, w_mrad, h_mrad)."""
        cam, optics = self.cfg.camera, self.cfg.optics
        bx1, by1, bx2, by2 = [float(v) for v in box_xyxy]
        xc = 0.5 * (bx1 + bx2)
        yc = 0.5 * (by1 + by2)
        f = float(optics.focal_length_px)
        opt_pan = math.atan2(-(xc - cam.optical_center[0]), f) * 1000.0
        opt_tilt = math.atan2(-(yc - cam.optical_center[1]), f) * 1000.0
        w_mrad = abs(math.atan2(bx2 - cam.optical_center[0], f) - math.atan2(bx1 - cam.optical_center[0], f)) * 1000.0
        h_mrad = abs(math.atan2(by2 - cam.optical_center[1], f) - math.atan2(by1 - cam.optical_center[1], f)) * 1000.0
        return float(pan_at_cap) + opt_pan, float(tilt_at_cap) + opt_tilt, float(w_mrad), float(h_mrad)

    def _world_angles_to_box(
        self,
        w_pan: float,
        w_tilt: float,
        w_mrad: float,
        h_mrad: float,
        pan_at_cap: float,
        tilt_at_cap: float,
    ) -> Optional[List[float]]:
        """
        Projects a saved world-space trunk zone into canonical 1280x720 pixel coordinates
        for the camera's current (pan_at_cap, tilt_at_cap) without moving the turret.
        Returns None if the trunk falls outside the visible frame.
        """
        cam, optics = self.cfg.camera, self.cfg.optics
        opt_pan = float(w_pan) - float(pan_at_cap)
        opt_tilt = float(w_tilt) - float(tilt_at_cap)
        if abs(opt_pan) > 1050.0 or abs(opt_tilt) > 700.0:
            return None
        f = float(optics.focal_length_px)
        xc = cam.optical_center[0] - f * math.tan(opt_pan / 1000.0)
        yc = cam.optical_center[1] - f * math.tan(opt_tilt / 1000.0)
        bw = max(6.0, f * abs(math.tan((opt_pan + 0.5 * w_mrad) / 1000.0) - math.tan((opt_pan - 0.5 * w_mrad) / 1000.0)))
        bh = max(10.0, f * abs(math.tan((opt_tilt + 0.5 * h_mrad) / 1000.0) - math.tan((opt_tilt - 0.5 * h_mrad) / 1000.0)))
        bx1, by1 = xc - 0.5 * bw, yc - 0.5 * bh
        bx2, by2 = xc + 0.5 * bw, yc + 0.5 * bh
        if bx1 < 6.0 or by1 < 6.0 or bx2 > (cam.frame_width - 6.0) or by2 > (cam.frame_height - 6.0):
            return None
        return [bx1, by1, bx2, by2]

    def _get_mask_bank_patches(self, mask: Dict[str, object]) -> List[np.ndarray]:
        """Decodes all persisted reference patches for a trunk mask (supports legacy single patch_b64)."""
        pw = int(mask.get("patch_w", 16))
        ph = int(mask.get("patch_h", 32))
        b64_list = mask.get("patches_b64")
        if not isinstance(b64_list, list) or not b64_list:
            legacy = mask.get("patch_b64")
            b64_list = [legacy] if isinstance(legacy, str) and legacy else []
        patches: List[np.ndarray] = []
        for b64_str in b64_list:
            p = decode_trunk_patch(b64_str, patch_w=pw, patch_h=ph)
            if p is not None:
                patches.append(p)
        return patches

    def _match_mask_against_live(
        self,
        mask: Dict[str, object],
        live_search_patch: Optional[np.ndarray],
        working_patch: Optional[np.ndarray] = None,
    ) -> Tuple[float, Optional[np.ndarray]]:
        """
        Evaluates live_search_patch against the volatile RAM working patch (if present)
        and all persisted bank patches, returning (best_corr, best_aligned_live_patch).
        """
        if live_search_patch is None:
            return 0.0, None
        best_corr = 0.0
        best_aligned: Optional[np.ndarray] = None

        candidates: List[np.ndarray] = []
        if working_patch is not None:
            candidates.append(np.clip(np.rint(working_patch), 0, 255).astype(np.uint8))
        candidates.extend(self._get_mask_bank_patches(mask))

        for ref_p in candidates:
            corr, aligned = match_trunk_patch_aligned(ref_p, live_search_patch)
            if corr > best_corr:
                best_corr = corr
                best_aligned = aligned
        return best_corr, best_aligned

    def _blend_working_patch_unlocked(
        self, mask_idx: int, aligned_live: np.ndarray, mono_now: float
    ) -> bool:
        """
        Gradually blends an appearance-verified live trunk patch into the volatile RAM
        working patch (never persisted to disk) at most once every TRUNK_DRIFT_INTERVAL_SEC.
        """
        last_ts = self._trunk_last_refresh_mono.get(mask_idx, -1e9)
        if (mono_now - last_ts) < self.TRUNK_DRIFT_INTERVAL_SEC:
            return False
        live_f = aligned_live.astype(np.float32)
        cur = self._trunk_working_patches.get(mask_idx)
        if cur is None or cur.shape != live_f.shape:
            self._trunk_working_patches[mask_idx] = live_f
        else:
            alpha = self.TRUNK_DRIFT_BLEND_ALPHA
            self._trunk_working_patches[mask_idx] = ((1.0 - alpha) * cur) + (alpha * live_f)
        self._trunk_last_refresh_mono[mask_idx] = mono_now
        return True

    def start_trunk_scan(self, state, duration_sec: Optional[float] = None) -> Tuple[bool, str]:
        """
        Starts a short clear-yard daylight scan IN PLACE (zero turret movement) that
        records persistent low/medium-confidence false PERSON detections (tree trunks/posts)
        with their world angles and 16x32 patches. Re-running under different lighting
        (sunny, overcast, snow) appends diverse patches into each trunk's 4-patch bank.
        """
        dur = float(duration_sec) if duration_sec is not None else self.TRUNK_SCAN_DURATION_SEC
        dur = max(2.0, min(20.0, dur))

        state.set_turret_mode("OFF")
        state.clear_primary_target()
        state.target_filter.reset()
        state.command_bus.request_trigger(0)
        state.command_bus.clear_motion()

        now = time.monotonic()
        with self._lock:
            self._walk_active = False
            self._bal_active = False
            self._bal_state = "IDLE"
            self._sweep_state = self._idle_sweep_state()
            self._trunk_scan_active = True
            self._trunk_scan_end_mono = now + dur
            self._trunk_scan_added = 0

        msg = f"TRUNK SCAN ({dur:.0f}s): Keep yard clear of people..."
        state.set_alert(msg, duration=dur)
        log.info(f"[SITE-CAL] Static trunk scan started ({dur:.1f}s, stationary).")
        return True, msg

    def step_trunk_scan(self, mono_now: float, state=None):
        """Completes the clear-yard static trunk scan when its timer expires."""
        finished = False
        total_masks = 0
        added = 0
        with self._lock:
            if self._trunk_scan_active and mono_now >= self._trunk_scan_end_mono:
                self._trunk_scan_active = False
                total_masks = len(self.data.static_trunk_masks)
                added = self._trunk_scan_added
                self._save_unlocked()
                finished = True
        if finished:
            msg = f"TRUNK SCAN COMPLETE: {total_masks} static trunk mask(s) saved (+{added} new)"
            log.info(f"[SITE-CAL] {msg}")
            if state is not None:
                state.set_alert(msg, duration=5.0)

    def ingest_trunk_scan_detections(
        self,
        veto_boxes: List[dict],
        frame_lores: Optional[np.ndarray],
        pan_at_cap: float,
        tilt_at_cap: float,
        is_monochrome: bool,
        mono_now: float,
    ) -> int:
        """
        Records static daylight PERSON false positives during an active clear-yard trunk scan.
        Appends up to TRUNK_MAX_PATCHES_PER_MASK diverse lighting patches per trunk.
        Never records VEHICLEs or high-confidence PERSON (>= 0.80) detections.
        """
        if is_monochrome or frame_lores is None or not veto_boxes:
            return 0
        with self._lock:
            if not self._trunk_scan_active:
                return 0

        recorded = 0
        for v in veto_boxes:
            if str(v.get("class", "")).upper() != "PERSON":
                continue
            score = float(v.get("score", 0.0))
            if score >= self.TRUNK_MAX_SUPPRESS_SCORE:
                continue
            box = v.get("box")
            if not box or len(box) != 4:
                continue
            patch = extract_trunk_patch(frame_lores, box, patch_w=16, patch_h=32, pad_px=0)
            if patch is None or float(patch.std()) < 6.0:
                continue
            w_pan, w_tilt, w_mrad, h_mrad = self._box_to_world_angles(box, pan_at_cap, tilt_at_cap)
            patch_b64 = encode_trunk_patch(patch)

            with self._lock:
                if not self._trunk_scan_active:
                    break
                merged = False
                for idx, m in enumerate(self.data.static_trunk_masks):
                    if (
                        abs(float(m["pan_mrad"]) - w_pan) <= self.TRUNK_MATCH_TOL_MRAD
                        and abs(float(m["tilt_mrad"]) - w_tilt) <= self.TRUNK_MATCH_TOL_MRAD
                    ):
                        n_prev = int(m.get("samples", 1))
                        alpha = 1.0 / float(n_prev + 1)
                        m["pan_mrad"] = round((1.0 - alpha) * float(m["pan_mrad"]) + alpha * w_pan, 1)
                        m["tilt_mrad"] = round((1.0 - alpha) * float(m["tilt_mrad"]) + alpha * w_tilt, 1)
                        m["w_mrad"] = round(max(float(m.get("w_mrad", w_mrad)), w_mrad), 1)
                        m["h_mrad"] = round(max(float(m.get("h_mrad", h_mrad)), h_mrad), 1)
                        m["max_score"] = round(max(float(m.get("max_score", score)), score), 3)
                        m["samples"] = n_prev + 1

                        # Maintain a diverse persisted multi-patch bank (up to 4 lighting conditions)
                        bank = [p for p in m.get("patches_b64", []) if isinstance(p, str) and p]
                        if not bank and isinstance(m.get("patch_b64"), str) and m["patch_b64"]:
                            bank = [m["patch_b64"]]
                        max_bank_corr = 0.0
                        for existing_p in self._get_mask_bank_patches(m):
                            c = compare_trunk_patch_live(existing_p, patch)
                            if c > max_bank_corr:
                                max_bank_corr = c
                        if max_bank_corr < self.TRUNK_BANK_DIVERSITY_CORR or not bank:
                            bank.append(patch_b64)
                            if len(bank) > self.TRUNK_MAX_PATCHES_PER_MASK:
                                bank = bank[-self.TRUNK_MAX_PATCHES_PER_MASK:]
                        m["patches_b64"] = bank
                        m["patch_b64"] = bank[-1]
                        # Refresh volatile RAM working patch to current verified lighting
                        self._trunk_working_patches[idx] = patch.astype(np.float32)
                        self._trunk_last_refresh_mono[idx] = mono_now
                        merged = True
                        break
                if not merged and len(self.data.static_trunk_masks) < self.TRUNK_MAX_MASKS:
                    new_idx = len(self.data.static_trunk_masks)
                    self.data.static_trunk_masks.append({
                        "pan_mrad": round(w_pan, 1),
                        "tilt_mrad": round(w_tilt, 1),
                        "w_mrad": round(w_mrad, 1),
                        "h_mrad": round(h_mrad, 1),
                        "patch_w": 16,
                        "patch_h": 32,
                        "patch_b64": patch_b64,
                        "patches_b64": [patch_b64],
                        "samples": 1,
                        "max_score": round(score, 3),
                    })
                    self._trunk_working_patches[new_idx] = patch.astype(np.float32)
                    self._trunk_last_refresh_mono[new_idx] = mono_now
                    self._trunk_scan_added += 1
                recorded += 1
        return recorded

    def clear_trunk_masks(self, state=None) -> Tuple[bool, str]:
        with self._lock:
            n_old = len(self.data.static_trunk_masks)
            self.data.static_trunk_masks = []
            self._trunk_scan_active = False
            self._trunk_scan_added = 0
            self._trunk_working_patches.clear()
            self._trunk_last_refresh_mono.clear()
            self._trunk_passive_check_mono = 0.0
            self._save_unlocked()
        msg = f"Cleared {n_old} static trunk mask(s)." if n_old else "No static trunk masks were saved."
        if state is not None and n_old:
            state.set_alert("STATIC TRUNK MASKS CLEARED", duration=3.0)
        return True, msg

    def refresh_visible_trunk_patches(
        self,
        frame_lores: Optional[np.ndarray],
        pan_cap: float,
        tilt_cap: float,
        hw_moving: bool,
        is_monochrome: bool,
        has_target: bool,
        has_active_veto: bool,
        mono_now: float,
    ) -> int:
        """
        Passive gradual-drift RAM patch refresh (ZERO turret/camera movement).
        While stationary in daylight with no active target or person/vehicle veto,
        checks each operator-registered trunk visible in the current frame and
        blends its aligned live patch (alpha=0.12, every 30s) ONLY when live
        correlation is already >= TRUNK_MIN_PATCH_CORR (0.80). Any sudden step-change
        (e.g., a person walking in front of the trunk) immediately freezes refresh.
        """
        if hw_moving or is_monochrome or has_target or has_active_veto or frame_lores is None:
            return 0

        with self._lock:
            if (
                self._walk_active
                or self._bal_active
                or self._trunk_scan_active
                or self._sweep_state == "SWEEPING"
                or not self.data.static_trunk_masks
            ):
                return 0
            if (mono_now - self._trunk_passive_check_mono) < 5.0:
                return 0
            self._trunk_passive_check_mono = mono_now
            snapshot = [
                (
                    idx,
                    dict(m),
                    self._trunk_working_patches.get(idx).copy() if idx in self._trunk_working_patches else None,
                    self._trunk_last_refresh_mono.get(idx, -1e9),
                )
                for idx, m in enumerate(self.data.static_trunk_masks)
            ]

        updates: List[Tuple[int, np.ndarray]] = []
        for idx, m, work_p, last_ts in snapshot:
            if (mono_now - last_ts) < self.TRUNK_DRIFT_INTERVAL_SEC:
                continue
            proj_box = self._world_angles_to_box(
                float(m["pan_mrad"]),
                float(m["tilt_mrad"]),
                float(m.get("w_mrad", 20.0)),
                float(m.get("h_mrad", 40.0)),
                pan_cap,
                tilt_cap,
            )
            if proj_box is None:
                continue
            pw = int(m.get("patch_w", 16))
            ph = int(m.get("patch_h", 32))
            live_search = extract_trunk_patch(frame_lores, proj_box, patch_w=pw, patch_h=ph, pad_px=2)
            corr, aligned = self._match_mask_against_live(m, live_search, working_patch=work_p)
            if aligned is not None and corr >= self.TRUNK_MIN_PATCH_CORR:
                updates.append((idx, aligned))

        if not updates:
            return 0

        refreshed = 0
        with self._lock:
            n_masks = len(self.data.static_trunk_masks)
            for idx, aligned in updates:
                if idx < n_masks and self._blend_working_patch_unlocked(idx, aligned, mono_now):
                    refreshed += 1
        return refreshed

    def filter_static_trunk_vetoes(
        self,
        veto_boxes: List[dict],
        frame_lores: Optional[np.ndarray],
        pan_at_cap: float,
        tilt_at_cap: float,
        is_monochrome: bool = False,
        mono_now: Optional[float] = None,
    ) -> Tuple[List[dict], List[dict]]:
        """
        Suppresses daylight PERSON false vetoes ONLY when:
          1. Not in Walk Cal, Shoot & Walk, or Trunk Scan.
          2. Detection is PERSON with score < TRUNK_MAX_SUPPRESS_SCORE (0.80) (never VEHICLE).
          3. Box center & size match a learned static trunk in world coordinates.
          4. Live 16x32 grayscale patch correlates >= TRUNK_MIN_PATCH_CORR (0.80) with
             either the trunk's volatile gradual-drift working patch or any persisted
             patch in its multi-lighting bank (if a real person walks in front of the
             trunk, correlation drops, drift freezes, and the full safety veto fires).
        """
        if not veto_boxes:
            return [], []

        now_ts = time.monotonic() if mono_now is None else float(mono_now)
        with self._lock:
            if self._walk_active or self._bal_active or self._trunk_scan_active:
                return list(veto_boxes), []
            snapshot = [
                (
                    idx,
                    dict(m),
                    self._trunk_working_patches.get(idx).copy() if idx in self._trunk_working_patches else None,
                )
                for idx, m in enumerate(self.data.static_trunk_masks)
            ]

        if not snapshot or is_monochrome or frame_lores is None:
            return list(veto_boxes), []

        active_vetoes: List[dict] = []
        suppressed: List[dict] = []
        drift_updates: List[Tuple[int, np.ndarray]] = []

        for v in veto_boxes:
            v_cls = str(v.get("class", "")).upper()
            v_score = float(v.get("score", 0.0))
            box = v.get("box")
            if v_cls != "PERSON" or v_score >= self.TRUNK_MAX_SUPPRESS_SCORE or not box or len(box) != 4:
                active_vetoes.append(v)
                continue

            w_pan, w_tilt, w_mrad, h_mrad = self._box_to_world_angles(box, pan_at_cap, tilt_at_cap)
            best_corr = -1.0
            best_idx = -1
            best_aligned: Optional[np.ndarray] = None

            for idx, m, work_p in snapshot:
                tol_pan = max(self.TRUNK_MATCH_TOL_MRAD, 0.75 * float(m.get("w_mrad", 20.0)))
                tol_tilt = max(self.TRUNK_MATCH_TOL_MRAD, 0.75 * float(m.get("h_mrad", 40.0)))
                if abs(float(m["pan_mrad"]) - w_pan) > tol_pan or abs(float(m["tilt_mrad"]) - w_tilt) > tol_tilt:
                    continue
                # Size guard: never suppress a much larger/closer real person in front of a tiny distant trunk
                max_h_mrad = max(95.0, float(m.get("h_mrad", 40.0)) * 1.8)
                if h_mrad > max_h_mrad:
                    continue
                pw = int(m.get("patch_w", 16))
                ph = int(m.get("patch_h", 32))
                live_patch = extract_trunk_patch(frame_lores, box, patch_w=pw, patch_h=ph, pad_px=2)
                corr, aligned = self._match_mask_against_live(m, live_patch, working_patch=work_p)
                if corr > best_corr:
                    best_corr = corr
                    best_idx = idx
                    best_aligned = aligned

            if best_idx >= 0 and best_corr >= self.TRUNK_MIN_PATCH_CORR:
                suppressed.append({
                    "class": v_cls,
                    "score": v_score,
                    "box": list(box),
                    "reason": f"STATIC_TRUNK(corr={best_corr:.2f})",
                })
                if best_aligned is not None:
                    drift_updates.append((best_idx, best_aligned))
            else:
                active_vetoes.append(v)

        if drift_updates:
            with self._lock:
                n_masks = len(self.data.static_trunk_masks)
                for idx, aligned in drift_updates:
                    if idx < n_masks:
                        self._blend_working_patch_unlocked(idx, aligned, now_ts)

        return active_vetoes, suppressed

    def cancel_calibration(self, state=None):
        with self._lock:
            self._walk_active = False
            self._bal_active = False
            self._bal_state = "IDLE"
            self._bal_impact_window.clear()
            self._trunk_scan_active = False
            if self._sweep_state == "SWEEPING":
                self._sweep_state = self._idle_sweep_state()
                self._sweep_returning_home = False
        if state is not None:
            state.command_bus.request_halt()
            state.set_alert("CALIBRATION CANCELED", duration=3.0)

    def reset_calibration(self, trigger_sweep: bool = False):
        with self._lock:
            op_h = self.data.operator_height_m
            self.data = SiteCalibrationData(operator_height_m=op_h)
            self._walk_active = False
            self._bal_active = False
            self._bal_state = "IDLE"
            self._trunk_scan_active = False
            self._trunk_scan_added = 0
            self._trunk_working_patches.clear()
            self._trunk_last_refresh_mono.clear()
            self._trunk_passive_check_mono = 0.0
            self._bal_shots.clear()
            self._bal_walk_inv_z.clear()
            self._bal_walk_tan_dep.clear()
            self._bal_impact_window.clear()
            self._walk_inv_z.clear()
            self._walk_tan_dep.clear()
            self._passive_inv_z.clear()
            self._passive_tan_dep.clear()
            self._sweep_state = "PENDING_DAYLIGHT" if trigger_sweep else "IDLE"
            if os.path.exists(self.cal_path):
                try:
                    os.remove(self.cal_path)
                except OSError:
                    pass
        log.info("[SITE-CAL] Site calibration reset.")

    # --- Runtime Hooks Called from VisionMain & HailoWildlifeDetector ---

    def step_boot_sweep(
        self,
        frame_lores: np.ndarray,
        lux: float,
        is_monochrome: bool,
        pan_cap: int,
        tilt_cap: int,
        hw_moving: bool,
        state,
        mono_now: float,
        safe_for_sweep: bool,
    ):
        """
        Advances the automatic daylight boot sweep state machine cleanly on Core-0
        without blocking camera capture.
        """
        with self._lock:
            sw_state = self._sweep_state
            walk_active = self._walk_active

        if walk_active or sw_state in ("IDLE", "DONE"):
            return

        is_daylight = (not is_monochrome) and (lux >= 60.0) and (float(frame_lores.mean()) >= 45.0)
        if not is_daylight:
            if sw_state == "SWEEPING":
                # Never queue a sweep for later: an unattended sweep could move the turret when nobody
                # has verified the area is clear. The operator must re-trigger it in daylight.
                # Return to home (0,0) so the turret is at a known position. Not request_halt(): a pending
                # HALT would drop the setpoint, and the sweep only ever commands pan setpoints at tilt=0.
                with self._lock:
                    self._sweep_state = self._idle_sweep_state()
                    self._sweep_returning_home = False
                    self._sweep_cmd_sent = False
                state.command_bus.request_trigger(0)
                state.command_bus.clear_motion()
                state.command_bus.request_setpoint(0, 0)
                state.set_alert("BOOT SWEEP ABORTED: Not enough daylight. Returning to 0,0. Re-run manually in daylight.", duration=6.0)
                log.warning("[SITE-CAL] Boot sweep aborted (insufficient Lux/color); returning to 0,0, not rescheduled.")
            return

        # 1. Check whether saved calibration matches the current physical site
        if sw_state == "CHECK_SITE":
            if abs(pan_cap) <= 25 and abs(tilt_cap) <= 25 and (not hw_moving):
                fp_now = compute_scene_fingerprint(frame_lores)
                with self._lock:
                    corr = compare_scene_fingerprints(self.data.site_fingerprint, fp_now)
                    if corr >= self.SITE_FINGERPRINT_MATCH_CORR:
                        self._sweep_state = "DONE"
                        log.info(f"[SITE-CAL] Scene matches saved site (corr={corr:.2f}). Skipping boot sweep.")
                        return
                    log.warning(
                        f"[SITE-CAL] New deployment location detected (scene corr={corr:.2f} < "
                        f"{self.SITE_FINGERPRINT_MATCH_CORR:.2f}). Resetting metric height and scheduling boot sweep."
                    )
                    self.data.boot_sweep_completed = False
                    self.data.yard_top_profile = {}
                    self.data.metric_source = "UNSET"
                    self.data.camera_mount_height_m = None
                    self.data.ground_slope_mrad = None
                    self._passive_inv_z.clear()
                    self._passive_tan_dep.clear()
                    self._sweep_state = "PENDING_DAYLIGHT"
            return

        # 2. Start sweep once conditions are safe (connected, standby, no target/recording)
        if sw_state == "PENDING_DAYLIGHT":
            if safe_for_sweep and state.is_serial_connected():
                self.start_boot_sweep(force=True)
            return

        # 3. Execute multi-stop pan sweep at tilt=0
        if sw_state == "SWEEPING":
            if not state.is_serial_connected():
                self.cancel_calibration(state)
                return
            mode, _ = state.get_turret_mode()
            if mode in ("ARMED", "CALIBRATE"):
                self.cancel_calibration(state)
                return

            with self._lock:
                returning = self._sweep_returning_home
                stops = list(self._sweep_stops)
                idx = self._sweep_idx
                cmd_sent = self._sweep_cmd_sent
                cmd_mono = self._sweep_cmd_mono
                settled_since = self._sweep_settled_since

            if returning:
                if (abs(pan_cap) <= 15 and abs(tilt_cap) <= 15 and not hw_moving) or (mono_now - cmd_mono > self.SWEEP_STOP_TIMEOUT_SEC):
                    fp_home = compute_scene_fingerprint(frame_lores)
                    with self._lock:
                        self.data.site_fingerprint = fp_home
                        self.data.yard_top_profile = dict(self._sweep_results)
                        self.data.roll_mrad = float(np.median(self._sweep_rolls)) if self._sweep_rolls else 0.0
                        self.data.boot_sweep_completed = bool(self._sweep_results)
                        self._sweep_state = "DONE"
                        self._sweep_returning_home = False
                        roll_mrad = self.data.roll_mrad
                        n_stops = len(self.data.yard_top_profile)
                        self._save_unlocked()

                    log.info(
                        f"[SITE-CAL] Boot sweep complete: {n_stops} treeline stops mapped | "
                        f"Roll:{math.degrees(roll_mrad / 1000.0):+.2f}deg"
                    )
                    if abs(roll_mrad) >= self.ROLL_WARN_MRAD:
                        side = "right" if roll_mrad > 0 else "left"
                        state.set_alert(
                            f"LEVEL MOUNT: Tilted {abs(math.degrees(roll_mrad / 1000.0)):.1f}deg {side}",
                            duration=8.0,
                        )
                    else:
                        state.set_alert(f"SITE SWEEP OK ({n_stops} stops)", duration=3.5)
                return

            if idx >= len(stops):
                state.command_bus.request_setpoint(0, 0)
                with self._lock:
                    self._sweep_returning_home = True
                    self._sweep_cmd_mono = mono_now
                return

            target_pan = stops[idx]
            if not cmd_sent:
                state.command_bus.request_setpoint(target_pan, 0)
                with self._lock:
                    self._sweep_cmd_sent = True
                    self._sweep_cmd_mono = mono_now
                    self._sweep_settled_since = None
                return

            at_stop = (abs(pan_cap - target_pan) <= 18) and (abs(tilt_cap) <= 18) and (not hw_moving)
            timed_out = (mono_now - cmd_mono) > self.SWEEP_STOP_TIMEOUT_SEC
            if at_stop:
                if settled_since is None:
                    with self._lock:
                        self._sweep_settled_since = mono_now
                    return
                if (mono_now - settled_since) < self.SWEEP_SETTLE_SEC:
                    return
            elif not timed_out:
                return

            # Measure treeline/yard ceiling and roll at this pan stop
            _, yt_mrad, r_mrad, conf = estimate_daylight_horizon_and_roll(
                frame_lores, self.cfg.camera, self.cfg.optics, tilt_mrad=tilt_cap
            )
            with self._lock:
                if yt_mrad is not None and conf >= 0.38:
                    self._sweep_results[str(int(pan_cap))] = round(yt_mrad, 1)
                    self._sweep_rolls.append(r_mrad)
                self._sweep_idx += 1
                self._sweep_cmd_sent = False
                self._sweep_settled_since = None

    def ingest_walk_test_detections(
        self,
        veto_boxes: List[dict],
        tilt_at_cap: float,
        eff_capture_mono: float,
        state=None,
    ) -> bool:
        """
        Ingests PERSON detections during an active 5'9" Walk-Test.
        Returns True if the walk-test auto-completed on this batch.
        """
        with self._lock:
            if not self._walk_active:
                return False
            elapsed = time.monotonic() - self._walk_start_mono
            op_h = self._walk_operator_height_m
            roll_mrad = self.data.roll_mrad
            last_ts = self._walk_last_sample_mono

        if elapsed > self.WALK_TEST_TIMEOUT_SEC:
            self.finish_walk_test(state)
            return True

        if eff_capture_mono <= last_ts + 0.15:
            return False

        cam, optics = self.cfg.camera, self.cfg.optics
        # Filter to valid standing PERSON boxes FIRST so horizontal non-person artifacts
        # (such as the paintball barrel tip in the upper-right) never block walk calibration
        standing_persons = []
        for v in veto_boxes:
            if str(v.get("class", "")).upper() != "PERSON" or float(v.get("score", 0.0)) < 0.45:
                continue
            bx1, by1, bx2, by2 = v["box"]
            bw = float(bx2 - bx1)
            bh = float(by2 - by1)
            if by1 < 10 or by2 > (cam.frame_height - 10):
                continue
            if bh < 30.0 or bw < 10.0 or (bh / bw) < 1.30:
                continue
            standing_persons.append((bx1, by1, bx2, by2))

        # Require a single unambiguous standing operator in view
        if len(standing_persons) != 1:
            return False

        bx1, by1, bx2, by2 = standing_persons[0]

        bh_raw = float(by2 - by1)
        pad_px = min(self.WALK_TEST_BOX_PAD_PX, 0.04 * bh_raw)
        by1_eff = float(by1) + pad_px
        by2_eff = float(by2) - pad_px

        xc = 0.5 * float(bx1 + bx2)
        roll_dy = (xc - cam.optical_center[0]) * math.tan(roll_mrad / 1000.0) if abs(roll_mrad) > 1e-4 else 0.0
        alpha = float(tilt_at_cap) / 1000.0
        dep_f = math.atan2((by2_eff - roll_dy) - cam.optical_center[1], optics.focal_length_px) - alpha
        dep_h = math.atan2((by1_eff - roll_dy) - cam.optical_center[1], optics.focal_length_px) - alpha

        inv_z = (math.tan(dep_f) - math.tan(dep_h)) / op_h
        if not (0.02 <= inv_z <= 0.35):  # ~2.8m to 50m operator distance
            return False

        auto_done = False
        with self._lock:
            if not self._walk_active:
                return False
            self._walk_inv_z.append(float(inv_z))
            self._walk_tan_dep.append(float(math.tan(dep_f)))
            self._walk_last_sample_mono = eff_capture_mono
            if len(self._walk_inv_z) >= self.WALK_TEST_AUTO_FINISH_SAMPLES:
                depths = [1.0 / u for u in self._walk_inv_z]
                span = float(np.percentile(depths, 90) - np.percentile(depths, 10))
                if span >= (self.WALK_TEST_MIN_DEPTH_SPAN_M + 1.5):
                    auto_done = True

        if auto_done:
            self.finish_walk_test(state)
            return True
        return False

    def observe_passive_wildlife(
        self,
        box_xyxy,
        tilt_at_cap: float,
        stadia_range_m: float,
        capture_mono: float,
    ) -> bool:
        """
        Hands-off fallback: accumulates (1 / stadia_range_m, tan(dep_feet)) from
        accepted wildlife detections when no Walk-Test has been run. Once 15+
        observations span >= 5 m in depth, solves (camera_mount_height_m,
        ground_slope_mrad) automatically and persists site_calibration.json.
        """
        with self._lock:
            if self.data.metric_source == "WALK_TEST":
                return False
            if capture_mono <= self._passive_last_sample_mono + 0.40:
                return False
            roll_mrad = self.data.roll_mrad

        bx1, by1, bx2, by2 = box_xyxy
        cam, optics = self.cfg.camera, self.cfg.optics
        if by1 < 10 or by2 > (cam.frame_height - 12):
            return False
        if not (optics.min_valid_range_m <= stadia_range_m <= optics.max_valid_range_m):
            return False

        xc = 0.5 * float(bx1 + bx2)
        roll_dy = (xc - cam.optical_center[0]) * math.tan(roll_mrad / 1000.0) if abs(roll_mrad) > 1e-4 else 0.0
        alpha = float(tilt_at_cap) / 1000.0
        dep_f = math.atan2((float(by2) - roll_dy) - cam.optical_center[1], optics.focal_length_px) - alpha
        inv_z = 1.0 / float(stadia_range_m)

        with self._lock:
            if self.data.metric_source == "WALK_TEST":
                return False
            self._passive_inv_z.append(inv_z)
            self._passive_tan_dep.append(float(math.tan(dep_f)))
            if len(self._passive_inv_z) > 120:
                self._passive_inv_z.pop(0)
                self._passive_tan_dep.pop(0)
            self._passive_last_sample_mono = capture_mono

            if len(self._passive_inv_z) < self.PASSIVE_MIN_SAMPLES:
                return False

            fit = fit_ground_plane_huber(
                self._passive_inv_z,
                self._passive_tan_dep,
                min_samples=self.PASSIVE_MIN_SAMPLES,
                min_depth_span_m=self.PASSIVE_MIN_DEPTH_SPAN_M,
            )
            if fit is None:
                return False

            height_m, slope_mrad, rms_mrad = fit
            if rms_mrad > 35.0:
                return False

            first_lock = self.data.metric_source != "PASSIVE_STADIA"
            self.data.camera_mount_height_m = height_m
            self.data.ground_slope_mrad = slope_mrad
            self.data.metric_source = "PASSIVE_STADIA"
            self.data.passive_samples = len(self._passive_inv_z)
            if first_lock or (self.data.passive_samples % 15 == 0):
                self._save_unlocked()
                log.info(
                    f"[SITE-CAL] Passive ground-plane converged: H={height_m:.2f}m | "
                    f"Slope={slope_mrad:+.1f}mrad (n={self.data.passive_samples}, rms={rms_mrad:.1f}mrad)"
                )
            return True
