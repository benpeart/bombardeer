"""Tests for exact quadratic-drag ballistics and Shoot & Stand Impact + Site Calibration."""

import math
import os
import tempfile
import time
from dataclasses import dataclass

import numpy as np

from bombardeer_pkg.config import load_config
from bombardeer_pkg.control.ballistics import (
    compute_deer_head_ceiling_mrad,
    compute_drag_ballistics,
    evaluate_ground_plane,
    fit_ballistics_2d,
    simulate_ground_impact_2d,
)
from bombardeer_pkg.control.site_calibration import DEFAULT_OPERATOR_HEIGHT_M, SiteCalibrationManager
from bombardeer_pkg.state import SystemState


def _make_standing_person_box(z_m: float, h_cam: float, slope_mrad: float, op_h: float, f: float = 540.4, cx: float = 640.0):
    """Projects a standing person of height op_h at horizontal distance z_m on sloped ground into 1280x720 box."""
    tan_s = math.tan(slope_mrad / 1000.0)
    dep_f = math.atan(tan_s + h_cam / z_m)
    dep_h = math.atan(tan_s + (h_cam - op_h) / z_m)
    y_bot = 360.0 + f * math.tan(dep_f)
    y_top = 360.0 + f * math.tan(dep_h)
    bh = max(25.0, y_bot - y_top)
    bw = bh / 2.6  # realistic standing aspect ratio (bh/bw = 2.6 >= 1.30)
    # Include the 1.0px YOLOv9 top/bottom box padding compensated by WALK_TEST_BOX_PAD_PX
    return [cx - 0.5 * bw, y_top - 1.0, cx + 0.5 * bw, y_bot + 1.0]


def test_exact_analytical_drag_matches_2d_ode_to_centimeters():
    cfg = load_config(env={})
    bal = cfg.ballistics
    bal.muzzle_velocity_m_s = 68.0
    bal.drag_k = 0.023
    h_cam, slope_rad = 2.26, 0.012
    for r_tgt in (15.0, 25.0, 36.6, 45.0):
        los_rad = math.atan2(-r_tgt * math.tan(slope_rad) - h_cam, r_tgt)
        r_slant = math.hypot(r_tgt, -r_tgt * math.tan(slope_rad) - h_cam)
        _, drop_mrad, _, _ = compute_drag_ballistics(r_slant, los_rad * 1000.0, 0.0, 0.0, bal)
        x_imp, _, _ = simulate_ground_impact_2d(68.0, 0.023, los_rad + drop_mrad / 1000.0, h_cam, slope_rad)
        assert abs(x_imp - r_tgt) < 0.25, f"At {r_tgt}m, 2D ODE hit {x_imp:.2f}m"


def test_fit_ballistics_2d_recovers_v0_drag_k_and_tilt_trim():
    true_v0, true_k, true_trim = 70.0, 0.0225, +24.0
    h_cam, slope_mrad = 2.20, 10.0
    shots = []
    for cmd_t in (-80, -30, 15, 60):
        x, y, _ = simulate_ground_impact_2d(true_v0, true_k, (cmd_t - true_trim) / 1000.0, h_cam, slope_mrad / 1000.0)
        shots.append((cmd_t, math.hypot(x, y - h_cam)))

    res = fit_ballistics_2d(shots, h_cam, slope_mrad)
    assert res is not None
    v0_f, k_f, trim_f, rms_m = res
    assert rms_m < 0.05
    assert abs(v0_f - true_v0) < 0.5
    assert abs(k_f - true_k) < 0.001
    assert abs(trim_f - true_trim) < 0.6


def test_shoot_and_stand_workflow_solves_site_and_ballistics_in_one_pass():
    cfg = load_config(env={})
    state = SystemState(cfg)
    state.update_health(serial_connected=True)
    with tempfile.TemporaryDirectory() as td:
        cal_path = os.path.join(td, "site_calibration.json")
        mgr = SiteCalibrationManager(cfg, cal_path=cal_path, auto_boot_sweep=False)
        state.site_calibration = mgr

        true_h, true_slope = 2.25, 14.0
        true_v0, true_k, true_trim = 66.0, 0.023, +26.0
        angles = [-80, -35, 15, 60]

        ok, _ = mgr.start_ballistic_cal(state, operator_height_m=DEFAULT_OPERATOR_HEIGHT_M, angles_mrad=angles)
        assert ok is True
        assert mgr.is_ballistic_cal_active() is True
        assert mgr.is_motion_owned() is True

        cap_t = 100.0
        for idx, ang in enumerate(angles):
            # 1. Turret reaches angle -> READY_TO_FIRE
            state.update_turret_telemetry(0, ang, False, time.monotonic())
            mgr.step_ballistic_cal(0, ang, False, state, time.monotonic())
            assert mgr.get_status_dict()["ballistic_cal"]["state"] == "READY_TO_FIRE"

            # 2. Safety veto blocks firing if person seen recently
            mgr.ingest_ballistic_detections([{"class": "PERSON", "score": 0.9, "box": [500, 200, 560, 400]}], ang, cap_t)
            ok_blocked, msg_b = mgr.fire_ballistic_shot(state, rounds=1)
            assert ok_blocked is False and "RANGE NOT CLEAR" in msg_b

            # 3. Clear range (>2s) -> fire succeeds -> transitions to FIRING -> WALK_TO_IMPACT
            mgr._bal_last_veto_mono = time.monotonic() - 3.0
            ok_fire, _ = mgr.fire_ballistic_shot(state, rounds=1)
            assert ok_fire is True
            assert mgr.get_status_dict()["ballistic_cal"]["state"] == "FIRING"
            mgr.step_ballistic_cal(0, ang, False, state, time.monotonic() + 1.0)
            assert mgr.get_status_dict()["ballistic_cal"]["state"] == "WALK_TO_IMPACT"

            # 4. Simulate operator walking out and standing on true impact point (camera leveled at tilt=0)
            x_imp, _, _ = simulate_ground_impact_2d(true_v0, true_k, (ang - true_trim) / 1000.0, true_h, true_slope / 1000.0)
            for z_walk in (max(6.0, x_imp - 4.0), x_imp, x_imp, x_imp):
                box = _make_standing_person_box(z_walk, true_h, true_slope, DEFAULT_OPERATOR_HEIGHT_M)
                cap_t += 0.25
                mgr.ingest_ballistic_detections([{"class": "PERSON", "score": 0.92, "box": box}], 0.0, cap_t)

            ok_mark, msg_m = mgr.mark_ballistic_impact(state)
            assert ok_mark is True, msg_m

        # All 4 angles marked -> auto-finished and solved BOTH site geometry AND ballistics!
        assert mgr.is_ballistic_cal_active() is False
        st = mgr.get_status_dict()
        assert st["metric_source"] == "WALK_TEST"
        assert abs(st["camera_mount_height_m"] - true_h) < 0.15
        assert abs(st["ground_slope_mrad"] - true_slope) < 6.0

        assert st["ballistics_source"] == "IMPACT_CAL"
        assert abs(st["muzzle_velocity_m_s"] - true_v0) < 2.5
        assert abs(st["drag_k"] - true_k) < 0.004
        assert abs(st["tilt_calibration_trim_mrad"] - true_trim) < 4.0

        # Active ballistics getter immediately reflects calibrated parameters
        active_bal, active_trim = mgr.get_ballistics_params(cfg.ballistics, cfg.optics)
        assert abs(active_bal.muzzle_velocity_m_s - st["muzzle_velocity_m_s"]) < 0.05
        assert abs(active_trim - st["tilt_calibration_trim_mrad"]) < 0.05

        # Reloading from disk preserves both site & ballistic calibration
        mgr2 = SiteCalibrationManager(cfg, cal_path=cal_path, auto_boot_sweep=False)
        assert mgr2.data.ballistics_source == "IMPACT_CAL"
        assert abs(mgr2.data.muzzle_velocity_m_s - st["muzzle_velocity_m_s"]) < 0.05


def test_shoot_and_stand_with_measured_ranges_anchors_landmark_pin_and_solves_exact_ballistics():
    cfg = load_config(env={})
    state = SystemState(cfg)
    state.update_health(serial_connected=True)
    with tempfile.TemporaryDirectory() as td:
        cal_path = os.path.join(td, "site_calibration.json")
        mgr = SiteCalibrationManager(cfg, cal_path=cal_path, auto_boot_sweep=False)
        state.site_calibration = mgr

        true_h, true_slope = 2.26, 12.0
        true_v0, true_k, true_trim = 68.5, 0.0225, +24.0
        angles = [-80, -35, 15, 60]

        ok, _ = mgr.start_ballistic_cal(state, operator_height_m=DEFAULT_OPERATOR_HEIGHT_M, angles_mrad=angles)
        assert ok is True

        cap_t = 500.0
        farthest_r = 0.0
        for ang in angles:
            state.update_turret_telemetry(0, ang, False, time.monotonic())
            mgr.step_ballistic_cal(0, ang, False, state, time.monotonic())
            mgr._bal_last_veto_mono = time.monotonic() - 3.0
            ok_f, _ = mgr.fire_ballistic_shot(state, rounds=2)
            assert ok_f is True
            mgr.step_ballistic_cal(0, ang, False, state, time.monotonic() + 1.0)

            x_imp, y_imp, _ = simulate_ground_impact_2d(
                true_v0, true_k, (ang - true_trim) / 1000.0, true_h, true_slope / 1000.0
            )
            slant_r = math.hypot(x_imp, y_imp - true_h)
            farthest_r = max(farthest_r, slant_r)

            # Only 1 standing detection on impact (zero walking frames!) + ground-truth laser rangefinder input
            box = _make_standing_person_box(x_imp, true_h, true_slope, DEFAULT_OPERATOR_HEIGHT_M)
            cap_t += 0.25
            mgr.ingest_ballistic_detections([{"class": "PERSON", "score": 0.90, "box": box}], 0.0, cap_t)
            ok_m, msg_m = mgr.mark_ballistic_impact(state, actual_range_m=slant_r)
            assert ok_m is True, msg_m

        st = mgr.get_status_dict()
        # Ground-truth measured ranges solve BOTH site geometry AND ballistics with high precision
        assert st["metric_source"] == "WALK_TEST"
        assert abs(st["camera_mount_height_m"] - true_h) < 0.08
        assert abs(st["ground_slope_mrad"] - true_slope) < 2.0

        assert st["ballistics_source"] == "IMPACT_CAL"
        assert st["ballistic_rms_m"] < 0.10
        assert abs(st["muzzle_velocity_m_s"] - true_v0) < 1.5
        assert abs(st["drag_k"] - true_k) < 0.0025
        assert abs(st["tilt_calibration_trim_mrad"] - true_trim) < 1.5

        # Automatically populated landmark_pin from the farthest measured impact (covers Pin Range!)
        assert st["landmark_pin"] is not None
        assert abs(st["landmark_pin"]["range_m"] - farthest_r) < 0.05


def test_evaluate_ground_plane_samples_yard_top_profile_per_column():
    cfg = load_config(env={})
    # Left side (+637 mrad) has treeline high up (~y=355),
    # Right side (-637 mrad) has treeline lower (~y=419).
    profile = {"-750": 120.0, "0": 50.0, "750": -20.0}
    y_bot = int(round(387.0 - cfg.optics.horizon_feet_margin_720))
    y_top = y_bot - 45

    ok_right, reason_right, _ = evaluate_ground_plane(
        [1000, y_top, 1080, y_bot],
        tilt_at_cap=0.0,
        stadia_range_m=25.0,
        max_animal_height_m=1.85,
        cam=cfg.camera,
        optics=cfg.optics,
        yard_top_mrad=50.0,
        use_ground_range=False,
        yard_top_profile=profile,
        pan_at_cap=0.0,
    )
    assert ok_right is False and "ABOVE_HORIZON" in reason_right

    ok_left, reason_left, _ = evaluate_ground_plane(
        [200, y_top, 280, y_bot],
        tilt_at_cap=0.0,
        stadia_range_m=25.0,
        max_animal_height_m=1.85,
        cam=cfg.camera,
        optics=cfg.optics,
        yard_top_mrad=50.0,
        use_ground_range=False,
        yard_top_profile=profile,
        pan_at_cap=0.0,
    )
    assert ok_left is True and reason_left is None


def test_deer_head_ceiling_is_continuous_across_horizon_transition():
    cfg = load_config(env={})
    cfg.optics.camera_mount_height_m = 1.86
    cfg.optics.ground_slope_mrad = 10.0
    prev_fh = None
    for yt in range(45, -10, -1):
        _, fh, _ = compute_deer_head_ceiling_mrad(cfg.optics, far_ground_mrad=float(yt))
        if prev_fh is not None:
            # Must vary smoothly (<= 1.5 mrad per 1 mrad step in far_ground_mrad; no 15 mrad jump)
            assert abs(fh - prev_fh) <= 1.5, f"Step discontinuity at yt={yt}: {prev_fh:.2f} -> {fh:.2f}"
        prev_fh = fh
