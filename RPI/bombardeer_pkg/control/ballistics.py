"""Pure mathematical functions for horizon geometry, parallax, drag ballistics, projections, and target kinematics."""

from dataclasses import dataclass
import math
from typing import Mapping, Optional, Tuple

import numpy as np

from bombardeer_pkg.config import BallisticsConfig, CameraConfig, OpticsConfig

# Western Virginia mature white-tailed buck head-up + antlers (~6'0" = 1.8288 m)
DEFAULT_MAX_DEER_HEIGHT_M = 6.0 * 12.0 * 0.0254


@dataclass(frozen=True)
class TargetKinematics:
    """Range- and optics-derived angular kinematic bounds for a live white-tailed deer."""

    max_v_pan_mrad_s: float
    max_v_tilt_mrad_s: float
    accel_pan_mrad_s2: float
    accel_tilt_mrad_s2: float
    meas_var_pan: float
    meas_var_tilt: float
    max_step_margin_pan_mrad: float
    max_step_margin_tilt_mrad: float
    max_radial_speed_m_s: float = 6.0


def compute_target_kinematics(
    range_m: float,
    optics: OpticsConfig,
    max_deer_speed_m_s: float = 12.0,
    max_deer_accel_m_s2: float = 3.5,
    max_radial_speed_m_s: float = 6.0,
    max_vertical_speed_m_s: float = 0.6,
    max_vertical_accel_m_s2: float = 0.5,
    bbox_jitter_pan_px: float = 3.0,
    body_jitter_pan_m: float = 0.08,
    bbox_jitter_tilt_px: float = 4.5,
    hw_max_v_pan_mrad_s: float = 850.0,
    hw_max_v_tilt_mrad_s: float = 180.0,
) -> TargetKinematics:
    """
    Derives world-space angular velocity/acceleration limits and measurement
    variances from live white-tailed deer speeds, target range, and camera optics.

    Physical basis (Western Virginia white-tailed deer):
      - Lateral sprint up to ~12 m/s (~27 mph) projected at range r (capped at HW 850 mrad/s).
      - Radial charge/retreat up to ~6 m/s gives ground-plane tilt rate
        omega_tilt = 1000 * H * v_r / (r^2 + H^2), plus modest vertical bounding.
      - Sustained tilt velocity is capped at 180 mrad/s so vertical box jitter or
        transient leaps can never inject runaway upward/downward coasting.
    """
    r = float(np.clip(range_m, max(1.0, optics.min_valid_range_m), optics.max_valid_range_m))
    h = max(0.5, float(optics.camera_mount_height_m))
    mrad_per_px = float(optics.mrad_per_pixel)

    # Pan: lateral running speed & acceleration projected at range r
    max_v_pan = min(hw_max_v_pan_mrad_s, (1000.0 * max_deer_speed_m_s) / r)
    accel_pan = float(np.clip((1000.0 * max_deer_accel_m_s2) / r, 25.0, 300.0))

    # Tilt: exact ground-plane radial motion H*v_r/(r^2 + H^2) + modest vertical bounding
    r2_h2 = (r * r) + (h * h)
    ground_v_tilt = (1000.0 * h * max_radial_speed_m_s) / r2_h2
    bound_v_tilt = (1000.0 * max_vertical_speed_m_s) / r
    max_v_tilt = min(hw_max_v_tilt_mrad_s, ground_v_tilt + bound_v_tilt)

    ground_a_tilt = (1000.0 * h * min(max_deer_accel_m_s2, 2.5)) / r2_h2
    bound_a_tilt = (1000.0 * max_vertical_accel_m_s2) / r
    accel_tilt = float(np.clip(ground_a_tilt + bound_a_tilt, 12.0, 80.0))

    # Measurement variance: optical pixel jitter + 1/R grazing head/body articulation shift
    sigma_pan_px = bbox_jitter_pan_px * mrad_per_px
    sigma_pan_body = (1000.0 * max(0.0, float(body_jitter_pan_m))) / r
    sigma_pan = max(1.5, math.hypot(sigma_pan_px, sigma_pan_body))
    sigma_tilt = max(2.5, bbox_jitter_tilt_px * mrad_per_px)

    return TargetKinematics(
        max_v_pan_mrad_s=max_v_pan,
        max_v_tilt_mrad_s=max_v_tilt,
        accel_pan_mrad_s2=accel_pan,
        accel_tilt_mrad_s2=accel_tilt,
        meas_var_pan=sigma_pan * sigma_pan,
        meas_var_tilt=sigma_tilt * sigma_tilt,
        max_step_margin_pan_mrad=3.0 * sigma_pan,
        max_step_margin_tilt_mrad=3.0 * sigma_tilt,
        max_radial_speed_m_s=float(max_radial_speed_m_s),
    )


def compute_horizon_y_720(
    tilt_mrad: float,
    cam: CameraConfig,
    optics: OpticsConfig,
    x_px: Optional[float] = None,
    roll_mrad: float = 0.0,
) -> float:
    """Computes horizon Y coordinate in canonical 1280x720 space for given turret tilt and optional camera roll."""
    angle_rad = (float(tilt_mrad) + optics.ground_slope_mrad) / 1000.0
    y_hor = cam.optical_center[1] + (optics.focal_length_px * math.tan(angle_rad)) + optics.horizon_y_offset_720
    if x_px is not None and abs(roll_mrad) > 1e-4:
        y_hor += (float(x_px) - cam.optical_center[0]) * math.tan(float(roll_mrad) / 1000.0)
    return float(np.clip(y_hor, 0.0, float(cam.frame_height)))


def compute_parallax_mrad(range_m: float, optics: OpticsConfig) -> Tuple[float, float]:
    """Returns (parallax_pan_mrad, parallax_tilt_mrad) for camera offset relative to bore."""
    safe_range_m = max(0.5, float(range_m))
    pan_mrad = (-optics.camera_offset_x_mm / (safe_range_m * 1000.0)) * 1000.0
    tilt_mrad = (optics.camera_offset_y_mm / (safe_range_m * 1000.0)) * 1000.0
    return pan_mrad, tilt_mrad


def image_px_to_world_mrad(
    cx: float,
    cy: float,
    pan_at_capture: float,
    tilt_at_capture: float,
    range_m: float,
    cam: CameraConfig,
    optics: OpticsConfig,
) -> Tuple[int, int]:
    """Converts a canonical 1280x720 image point into parallax-compensated world (pan, tilt) mrad."""
    p_pan, p_tilt = compute_parallax_mrad(range_m, optics)
    dx = -(cx - cam.optical_center[0])
    dy = -(cy - cam.optical_center[1])
    opt_pan = math.atan2(dx, optics.focal_length_px) * 1000.0 + p_pan
    opt_tilt = math.atan2(dy, optics.focal_length_px) * 1000.0 + p_tilt
    return int(round(pan_at_capture + opt_pan)), int(round(tilt_at_capture + opt_tilt))


def project_world_to_image_px(
    world_pan: float,
    world_tilt: float,
    cur_pan: float,
    cur_tilt: float,
    range_m: float,
    cam: CameraConfig,
    optics: OpticsConfig,
) -> Tuple[float, float]:
    """
    Inverse projection: projects a world-space target (pan, tilt) back into current
    canonical 1280x720 pixel coordinates using live turret telemetry. Prevents stale
    tracking crops during rapid turret slews.
    """
    p_pan, p_tilt = compute_parallax_mrad(range_m, optics)
    opt_pan = float(np.clip((world_pan - cur_pan) - p_pan, -1100.0, 1100.0))
    opt_tilt = float(np.clip((world_tilt - cur_tilt) - p_tilt, -1100.0, 1100.0))
    dx = optics.focal_length_px * math.tan(opt_pan / 1000.0)
    dy = optics.focal_length_px * math.tan(opt_tilt / 1000.0)
    cx = float(np.clip(cam.optical_center[0] - dx, 0.0, float(cam.frame_width)))
    cy = float(np.clip(cam.optical_center[1] - dy, 0.0, float(cam.frame_height)))
    return cx, cy


def compute_drag_ballistics(
    range_m: float,
    current_tilt_mrad: float,
    tgt_v_pan: float,
    tgt_v_tilt: float,
    bal: BallisticsConfig,
) -> Tuple[float, float, float, float]:
    """
    Computes (tof_sec, drop_mrad, lead_pan_mrad, lead_tilt_mrad) under quadratic air drag.

    Uses the exact analytical drop integral for quadratic drag (matching a full 2D
    numerical ODE to ~1 cm at 40 yards):
        drop(R) = g * cos(tilt) / (4 * k^2 * v0^2) * (exp(2 * k * R) - 2 * k * R - 1)
    and smoothly reduces to 0.5 * g * cos(tilt) * (R / v0)^2 as k -> 0.
    """
    if range_m <= 0.0:
        return 0.0, 0.0, 0.0, 0.0
    v0 = max(1.0, float(bal.muzzle_velocity_m_s))
    k = max(0.0, float(bal.drag_k))
    tilt_rad = float(current_tilt_mrad) / 1000.0
    g_eff = float(bal.gravity_m_s2) * math.cos(tilt_rad)
    if k < 1e-6:
        tof_sec = range_m / v0
        drop_m = 0.5 * g_eff * (tof_sec ** 2)
    else:
        kr = k * range_m
        tof_sec = (math.exp(kr) - 1.0) / (k * v0)
        kr2 = 2.0 * kr
        drop_m = (g_eff / (4.0 * k * k * v0 * v0)) * (math.exp(kr2) - kr2 - 1.0)
    drop_mrad = (drop_m / range_m) * 1000.0
    return tof_sec, drop_mrad, tgt_v_pan * tof_sec, tgt_v_tilt * tof_sec


def simulate_ground_impact_2d(
    v0_m_s: float,
    drag_k: float,
    launch_tilt_rad: float,
    camera_mount_height_m: float,
    ground_slope_rad: float = 0.0,
    gravity_m_s2: float = 9.81,
    dt: float = 0.002,
) -> Tuple[float, float, float]:
    """
    Simulates a 2D quadratic-drag projectile launched from (0, camera_mount_height_m)
    at launch_tilt_rad (+ = UP) until it intersects the sloped ground plane
    y_ground(x) = -x * tan(ground_slope_rad) (positive slope = downhill).

    Returns (impact_x_m, impact_y_m, tof_sec).
    """
    x, y = 0.0, float(camera_mount_height_m)
    vx = max(1.0, float(v0_m_s)) * math.cos(launch_tilt_rad)
    vy = max(1.0, float(v0_m_s)) * math.sin(launch_tilt_rad)
    k = max(0.0, float(drag_k))
    g = float(gravity_m_s2)
    tan_s = math.tan(float(ground_slope_rad))
    t = 0.0
    prev_x, prev_y, prev_t = x, y, t
    max_steps = int(6.0 / max(1e-4, dt))
    for _ in range(max_steps):
        y_gnd = -x * tan_s
        if t > 0.005 and y <= y_gnd:
            prev_gnd = -prev_x * tan_s
            d0 = prev_y - prev_gnd
            d1 = y - y_gnd
            alpha = d0 / max(1e-9, d0 - d1)
            return (
                prev_x + alpha * (x - prev_x),
                prev_y + alpha * (y - prev_y),
                prev_t + alpha * (t - prev_t),
            )
        prev_x, prev_y, prev_t = x, y, t
        v = math.hypot(vx, vy)
        vx += (-k * v * vx) * dt
        vy += (-k * v * vy - g) * dt
        x += vx * dt
        y += vy * dt
        t += dt
    return x, y, t


def fit_ballistics_2d(
    shots,
    camera_mount_height_m: float,
    ground_slope_mrad: float,
    default_drag_k: float = 0.022,
    gravity_m_s2: float = 9.81,
) -> Optional[Tuple[float, float, float, float]]:
    """
    Fits (muzzle_velocity_m_s, drag_k, tilt_calibration_trim_mrad, rms_range_err_m)
    from a list of (cmd_tilt_mrad, impact_slant_range_m) pairs using damped
    Gauss-Newton (Levenberg-Marquardt) in pure NumPy.

    Sign convention (matching motion_servo.py):
        world_tilt = aim_base_tilt + drop_mrad + tilt_calibration_trim_mrad
        => physical launch_tilt_mrad = cmd_tilt_mrad - tilt_calibration_trim_mrad

    Requires >= 2 shots. With 2 shots, holds drag_k at default_drag_k (0.022 /m
    for .68 cal paintballs) and solves (v0, tilt_trim). With >= 3 shots, fits
    all three parameters jointly within physical bounds.
    """
    valid_shots = [
        (float(t_mrad), float(r_m))
        for t_mrad, r_m in shots
        if math.isfinite(float(t_mrad)) and math.isfinite(float(r_m)) and 3.0 <= float(r_m) <= 120.0
    ]
    if len(valid_shots) < 2:
        return None

    h_cam = max(0.35, float(camera_mount_height_m))
    slope_rad = float(ground_slope_mrad) / 1000.0
    lb = np.array([35.0, 0.006, -120.0], dtype=np.float64)
    ub = np.array([115.0, 0.040, +120.0], dtype=np.float64)

    def _residuals(p: np.ndarray) -> np.ndarray:
        v0, dk, trim = float(p[0]), float(p[1]), float(p[2])
        res = np.zeros(len(valid_shots), dtype=np.float64)
        for i, (cmd_t, r_obs) in enumerate(valid_shots):
            launch_rad = (cmd_t - trim) / 1000.0
            x_p, y_p, _ = simulate_ground_impact_2d(v0, dk, launch_rad, h_cam, slope_rad, gravity_m_s2=gravity_m_s2)
            r_pred = math.hypot(x_p, y_p - h_cam)
            res[i] = r_pred - r_obs
        return res

    # Multi-start grid over (v0, trim) for global convergence
    best_p = np.array([75.0, float(np.clip(default_drag_k, lb[1], ub[1])), 0.0], dtype=np.float64)
    best_cost = float("inf")
    for v_init in (55.0, 75.0, 95.0):
        for t_init in (-40.0, 0.0, 40.0):
            p0 = np.array([v_init, best_p[1], t_init], dtype=np.float64)
            c = float(np.sum(_residuals(p0) ** 2))
            if c < best_cost:
                best_cost = c
                best_p = p0

    fit_k = len(valid_shots) >= 3
    cols = [0, 1, 2] if fit_k else [0, 2]
    p = best_p.copy()
    lam = 1e-2
    eps = np.array([0.2, 0.0005, 0.2], dtype=np.float64)

    for _ in range(30):
        r = _residuals(p)
        cost = float(np.dot(r, r))
        J = np.zeros((len(valid_shots), len(cols)), dtype=np.float64)
        for ci, idx in enumerate(cols):
            dp = np.zeros(3, dtype=np.float64)
            dp[idx] = eps[idx]
            J[:, ci] = (_residuals(p + dp) - r) / eps[idx]
        H = J.T @ J + lam * np.eye(len(cols))
        g_vec = J.T @ r
        try:
            step_sub = -np.linalg.solve(H, g_vec)
        except np.linalg.LinAlgError:
            lam *= 10.0
            continue
        p_new = p.copy()
        for ci, idx in enumerate(cols):
            p_new[idx] = float(np.clip(p[idx] + step_sub[ci], lb[idx], ub[idx]))
        r_new = _residuals(p_new)
        cost_new = float(np.dot(r_new, r_new))
        if cost_new < cost:
            p = p_new
            lam = max(1e-5, lam * 0.5)
            if abs(cost - cost_new) < 1e-6:
                break
        else:
            lam = min(1e4, lam * 5.0)

    r_final = _residuals(p)
    rms_m = float(math.sqrt(float(np.mean(r_final ** 2))))
    return float(p[0]), float(p[1]), float(p[2]), rms_m


def interpolate_pan_profile(profile: Optional[Mapping[str, float]], pan_mrad: float) -> Optional[float]:
    """Linearly interpolates a pan-indexed treeline profile ({str(pan_mrad): yt_mrad}) at pan_mrad."""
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


def evaluate_ground_plane(
    box_xyxy,
    tilt_at_cap: float,
    stadia_range_m: float,
    max_animal_height_m: float,
    cam: CameraConfig,
    optics: OpticsConfig,
    roll_mrad: float = 0.0,
    yard_top_mrad: Optional[float] = None,
    use_ground_range: bool = True,
    yard_top_profile: Optional[Mapping[str, float]] = None,
    pan_at_cap: float = 0.0,
) -> Tuple[bool, Optional[str], float]:
    """
    Checks above-horizon/treeline feet veto, ground-plane physical height veto, and returns
    (accepted, reject_reason, fused_range_m).

    - When yard_top_mrad is provided (from daylight boot sweep), it defines the visual
      yard ceiling for ABOVE_HORIZON while optics.ground_slope_mrad defines the metric
      ground plane for r_ground and HEIGHT.
    - When use_ground_range is False (new site prior to walk-test or passive convergence),
      ABOVE_HORIZON still protects against sky/treetop false positives while returning
      stadia_range_m without risking false HEIGHT rejections from a stale mount height.
    """
    bx1, by1, bx2, by2 = box_xyxy
    bh_px = float(max(1, by2 - by1))
    x_center = 0.5 * float(bx1 + bx2)
    y_bottom = float(by2)

    roll_dy = (
        (x_center - cam.optical_center[0]) * math.tan(float(roll_mrad) / 1000.0)
        if abs(roll_mrad) > 1e-4
        else 0.0
    )

    eff_yard_top = yard_top_mrad
    if yard_top_profile:
        col_opt_pan = math.atan2(-(x_center - cam.optical_center[0]), optics.focal_length_px) * 1000.0
        yt_col = interpolate_pan_profile(yard_top_profile, float(pan_at_cap) + col_opt_pan)
        if yt_col is not None:
            eff_yard_top = yt_col

    if eff_yard_top is not None:
        ceil_rad = (float(tilt_at_cap) + float(eff_yard_top)) / 1000.0
        y_ceiling = float(np.clip(
            cam.optical_center[1] + (optics.focal_length_px * math.tan(ceil_rad)) + roll_dy,
            0.0,
            float(cam.frame_height),
        ))
    else:
        y_ceiling = compute_horizon_y_720(tilt_at_cap, cam, optics, x_px=x_center, roll_mrad=roll_mrad)

    min_feet_y = y_ceiling - optics.horizon_feet_margin_720
    if y_bottom < min_feet_y:
        return False, f"ABOVE_HORIZON(y2:{by2}<{min_feet_y:.0f})", stadia_range_m

    if not use_ground_range:
        return True, None, float(np.clip(stadia_range_m, optics.min_valid_range_m, optics.max_valid_range_m))

    y_bottom_unrolled = y_bottom - roll_dy
    opt_dep_mrad = math.atan2(y_bottom_unrolled - cam.optical_center[1], optics.focal_length_px) * 1000.0
    net_dep_mrad = opt_dep_mrad - float(tilt_at_cap) - optics.ground_slope_mrad
    if net_dep_mrad >= 25.0 and y_bottom < (cam.frame_height - 8):
        r_ground = optics.camera_mount_height_m / math.sin(net_dep_mrad / 1000.0)
        cross_slope_sin = abs(math.sin(float(pan_at_cap) / 1000.0))
        # Only enforce the hard HEIGHT veto when depression is steep enough (>= 40 mrad)
        # to avoid shallow-angle 1/theta blowups from night IR leg occlusion or terrain
        # undulation. Add a small base jitter margin (~4 mrad) plus pan cross-slope margin
        # (up to +25 mrad at 90 deg pan) while keeping mid/close-range tall vetoes sharp.
        if net_dep_mrad >= 40.0:
            height_margin_mrad = 4.0 + (25.0 * cross_slope_sin)
            r_ground_conservative = optics.camera_mount_height_m / math.sin(
                min(1.45, (net_dep_mrad + height_margin_mrad) / 1000.0)
            )
            est_height_m = (bh_px * r_ground_conservative) / optics.focal_length_px
            if est_height_m > max_animal_height_m:
                return False, f"HEIGHT({est_height_m:.2f}m)", stadia_range_m
        # Inverse-variance range fusion: ground-plane relative error grows as
        # sigma_theta / net_dep (1/theta^2 range sensitivity at long range, plus
        # cross-slope uncertainty when panned sideways), while stadia relative error
        # (~18% from deer posture/size) stays roughly constant.
        net_dep_rad = max(0.025, net_dep_mrad / 1000.0)
        sigma_theta_rad = 0.015 + (0.025 * cross_slope_sin)
        rel_sigma_gnd = sigma_theta_rad / net_dep_rad
        rel_sigma_stadia = 0.18
        var_g = rel_sigma_gnd * rel_sigma_gnd
        var_s = rel_sigma_stadia * rel_sigma_stadia
        w_ground = var_s / (var_g + var_s)
        r_fused = (w_ground * r_ground) + ((1.0 - w_ground) * stadia_range_m)
        clamped = float(np.clip(r_fused, optics.min_valid_range_m, optics.max_valid_range_m))
        return True, None, clamped

    return True, None, stadia_range_m


def compute_deer_head_ceiling_mrad(
    optics: OpticsConfig,
    max_deer_height_m: float = DEFAULT_MAX_DEER_HEIGHT_M,
    far_ground_mrad: Optional[float] = None,
    terrain_margin_mrad: float = 14.0,
) -> Tuple[float, float, float]:
    """
    Computes the highest elevation angle (in depression-positive mrad; lower / more
    negative = higher in image) that a standing deer of physical height
    max_deer_height_m can reach anywhere between optics.min_valid_range_m and the
    far yard edge.

    Pinhole perspective law on a ground plane with slope s and camera height H_cam:
      dep_head(Z) = s + atan((H_cam - H_deer) / Z)

    Returns (ceiling_mrad, far_head_mrad, near_head_mrad) in depression-positive mrad.
    """
    h_cam = max(0.35, float(optics.camera_mount_height_m))
    h_deer = max(0.50, float(max_deer_height_m))
    s_mrad = float(optics.ground_slope_mrad)
    r_min = max(2.0, float(optics.min_valid_range_m))
    r_max = max(r_min + 1.0, float(optics.max_valid_range_m))

    r_far_cap = float(np.clip(optics.max_engage_range_m, r_min, r_max))
    r_far = r_far_cap
    if far_ground_mrad is not None:
        net_far_dep_mrad = float(far_ground_mrad) - s_mrad
        if net_far_dep_mrad > 1.0:
            r_est = h_cam / math.sin(min(1.2, net_far_dep_mrad / 1000.0))
            r_far = float(np.clip(r_est, r_min, r_far_cap))
        else:
            r_far = r_far_cap

    dh = h_cam - h_deer
    near_head_mrad = s_mrad + math.atan2(dh, r_min) * 1000.0
    far_head_mrad = s_mrad + math.atan2(dh, r_far) * 1000.0
    if far_ground_mrad is not None:
        far_head_from_edge = float(far_ground_mrad) - (math.atan2(h_deer, r_far) * 1000.0)
        far_head_mrad = min(far_head_mrad, far_head_from_edge)

    ceiling_mrad = min(near_head_mrad, far_head_mrad) - float(terrain_margin_mrad)
    return float(ceiling_mrad), float(far_head_mrad), float(near_head_mrad)


def compute_target_elevation_ceiling_mrad(
    range_m: float,
    optics: OpticsConfig,
    max_deer_height_m: float = DEFAULT_MAX_DEER_HEIGHT_M,
    far_ground_mrad: Optional[float] = None,
    margin_mrad: float = 25.0,
) -> float:
    """
    Computes the maximum physically valid target elevation angle in turret
    world_tilt coordinates (+mrad = UP, -mrad = DOWN) for a deer at range_m.

    Negates depression-positive ground-plane geometry so motion_servo.py can
    clamp target base_tilt directly (before adding ballistic drop + trim),
    preventing upward slews into overhanging eaves or sky on both elevated
    (~2.3 m) and sawhorse (~1.0 m) mounts.
    """
    r_min = max(2.0, float(optics.min_valid_range_m))
    r_max = max(r_min + 1.0, float(optics.max_valid_range_m))
    r = float(np.clip(range_m, r_min, r_max))
    h_cam = max(0.35, float(optics.camera_mount_height_m))
    h_deer = max(0.50, float(max_deer_height_m))
    s_mrad = float(optics.ground_slope_mrad)

    dep_head_mrad = s_mrad + math.atan2(h_cam - h_deer, r) * 1000.0
    if far_ground_mrad is not None:
        r_far_cap = float(np.clip(optics.max_engage_range_m, r_min, r_max))
        net_far_dep_mrad = float(far_ground_mrad) - s_mrad
        if net_far_dep_mrad > 1.0:
            r_est = h_cam / math.sin(min(1.2, net_far_dep_mrad / 1000.0))
            r_far = float(np.clip(r_est, r_min, r_far_cap))
        else:
            r_far = r_far_cap
        dep_from_edge = float(far_ground_mrad) - (math.atan2(h_deer, r_far) * 1000.0)
        dep_head_mrad = min(dep_head_mrad, dep_from_edge)

    # Convert depression-positive angle to elevation-positive turret tilt + margin
    return float(-dep_head_mrad + float(margin_mrad))
