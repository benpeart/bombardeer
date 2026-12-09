"""Regression tests for site-specific Shoot & Walk stop planning and Fire Again (refire)."""

import base64
import math
import time

from bombardeer_pkg.config import load_config
from bombardeer_pkg.control.ballistics import simulate_ground_impact_2d
from bombardeer_pkg.control.site_calibration import (
    SiteCalibrationManager,
    solve_tilt_for_ground_range_mrad,
)
from bombardeer_pkg.state import SystemState


def _make_state(tmp_path):
    cfg = load_config(base_dir=str(tmp_path), env={"BOMBARDEER_PASS": "secret_pass_123"})
    state = SystemState(cfg)
    state.update_health(serial_connected=True, hailo_available=True)
    state.update_turret_telemetry(0, 0, False, time.monotonic())
    return cfg, state


def test_solve_tilt_for_ground_range_matches_simulation():
    """Bisection solver should recover the exact impact range across mount heights."""
    for h_cam, slope_mrad in ((0.95, 0.0), (1.50, 15.0), (2.20, 25.0)):
        for target_r in (10.0, 17.0, 26.0, 35.0):
            cmd_t = solve_tilt_for_ground_range_mrad(
                target_r,
                v0_m_s=90.0,
                drag_k=0.022,
                tilt_trim_mrad=-10.0,
                camera_mount_height_m=h_cam,
                ground_slope_mrad=slope_mrad,
            )
            x, y, _ = simulate_ground_impact_2d(
                90.0, 0.022, (cmd_t - (-10.0)) / 1000.0, h_cam, slope_mrad / 1000.0
            )
            r_actual = math.hypot(x, y - h_cam)
            assert abs(r_actual - target_r) <= 0.6, (
                f"H={h_cam} slope={slope_mrad} target={target_r} -> cmd={cmd_t} landed at {r_actual:.2f}m"
            )


def test_site_specific_angles_adapt_to_mount_height_and_treeline(tmp_path):
    """High porch mounts should aim steeper down than low sawhorse mounts, and cap inside treeline."""
    _, state_low = _make_state(tmp_path / "low")
    state_low.site_calibration.data.camera_mount_height_m = 0.90
    state_low.site_calibration.data.ground_slope_mrad = 0.0
    ok, _ = state_low.site_calibration.start_ballistic_cal(state_low)
    assert ok
    ang_low = state_low.site_calibration.get_status_dict()["ballistic_cal"]["angles_mrad"]

    _, state_high = _make_state(tmp_path / "high")
    state_high.site_calibration.data.camera_mount_height_m = 2.20
    state_high.site_calibration.data.ground_slope_mrad = 20.0
    ok, _ = state_high.site_calibration.start_ballistic_cal(state_high)
    assert ok
    ang_high = state_high.site_calibration.get_status_dict()["ballistic_cal"]["angles_mrad"]

    # Higher mount + downhill slope must aim significantly steeper downward for the same near range
    assert ang_high[0] < ang_low[0] - 80

    # Treeline cap: a close treeline at +75 mrad with H=1.5m & slope=0 (~20m yard edge) caps target ranges <= 18m
    _, state_short = _make_state(tmp_path / "short_yard")
    state_short.site_calibration.data.camera_mount_height_m = 1.50
    state_short.site_calibration.data.ground_slope_mrad = 0.0
    state_short.site_calibration.data.yard_top_profile = {"0": 75.0}
    ok, _ = state_short.site_calibration.start_ballistic_cal(state_short)
    assert ok
    ranges_short = state_short.site_calibration.get_status_dict()["ballistic_cal"]["target_ranges_m"]
    assert max(ranges_short) <= 18.5


def test_refire_reaims_same_stop_with_safety_lockout_and_single_round(tmp_path):
    """Fire Again keeps the same stop index, re-arms the 2s clear-range lockout, and fires single rounds."""
    cfg, state = _make_state(tmp_path)
    cal = state.site_calibration
    ok, _ = cal.start_ballistic_cal(state)
    assert ok
    st0 = cal.get_status_dict()["ballistic_cal"]
    first_ang = st0["current_angle_mrad"]

    # Arrive at first stop -> READY_TO_FIRE
    now = time.monotonic()
    cal.step_ballistic_cal(0, first_ang, False, state, now)
    assert cal.get_status_dict()["ballistic_cal"]["state"] == "READY_TO_FIRE"

    # Simulate 2.5s clear range and fire
    cal._bal_last_veto_mono = now - 2.5
    state.update_turret_telemetry(0, first_ang, False, now)
    state.command_bus.drain()
    ok, _ = cal.fire_ballistic_shot(state)
    assert ok
    cmds = state.command_bus.drain()
    trig_cmds = [c for c in cmds if c["cmd"] == "TRIGGER"]
    assert trig_cmds and trig_cmds[0]["state"] == 1
    assert trig_cmds[0]["pulse_len"] <= 0.10  # Single round only

    # Finish firing -> WALK_TO_IMPACT
    cal.step_ballistic_cal(0, first_ang, False, state, time.monotonic() + 1.0)
    assert cal.get_status_dict()["ballistic_cal"]["state"] == "WALK_TO_IMPACT"

    # Operator couldn't find paintball -> Fire Again
    state.command_bus.drain()
    ok, _ = cal.refire_ballistic_shot(state)
    assert ok
    st_re = cal.get_status_dict()["ballistic_cal"]
    assert st_re["state"] == "AIMING"
    assert st_re["step_index"] == 0
    assert st_re["current_angle_mrad"] == first_ang
    assert st_re["shots"] == []
    assert st_re["range_clear"] is False  # Mandatory 2s lockout re-armed

    # Verify setpoint sent back to first_ang
    cmds = state.command_bus.drain()
    sp = [c for c in cmds if c["cmd"] == "SETPOINT"]
    assert sp and sp[-1]["tilt"] == first_ang


def test_adaptive_replan_after_shot1_shifts_remaining_stops(tmp_path):
    """If Shot 1 lands farther than expected (e.g. unexpected porch height), remaining stops adjust down."""
    _, state = _make_state(tmp_path)
    cal = state.site_calibration
    ok, _ = cal.start_ballistic_cal(state)
    assert ok
    st0 = cal.get_status_dict()["ballistic_cal"]
    orig_stop2 = st0["angles_mrad"][1]
    first_ang = st0["angles_mrad"][0]

    # Advance to WALK_TO_IMPACT on Stop 1
    now = time.monotonic()
    cal.step_ballistic_cal(0, first_ang, False, state, now)
    cal._bal_last_veto_mono = now - 2.5
    state.update_turret_telemetry(0, first_ang, False, now)
    assert cal.fire_ballistic_shot(state)[0]
    cal.step_ballistic_cal(0, first_ang, False, state, time.monotonic() + 1.0)

    # Mark Shot 1 as landing at 22m instead of planned ~10m (actual trajectory much flatter/higher)
    ok, _ = cal.mark_ballistic_impact(state, actual_range_m=22.0)
    assert ok
    new_stop2 = cal.get_status_dict()["ballistic_cal"]["angles_mrad"][1]
    assert new_stop2 < orig_stop2


def test_web_api_ballistic_refire_endpoint(tmp_path):
    """POST /api/site_calibration with action=ballistic_refire works and rejects when not in WALK_TO_IMPACT."""
    from bombardeer_pkg.web.app import create_app
    cfg, state = _make_state(tmp_path)
    app = create_app(cfg, state)
    client = app.test_client()
    auth_hdr = {
        "Authorization": "Basic " + base64.b64encode(f"{cfg.web.auth_user}:{cfg.web.auth_pass}".encode()).decode()
    }

    # Not active -> 409
    r = client.post("/api/site_calibration", json={"action": "ballistic_refire"}, headers=auth_hdr)
    assert r.status_code == 409

    # Start -> fire -> WALK_TO_IMPACT -> refire -> 200
    assert client.post("/api/site_calibration", json={"action": "ballistic_start"}, headers=auth_hdr).status_code == 200
    cal = state.site_calibration
    first_ang = cal.get_status_dict()["ballistic_cal"]["current_angle_mrad"]
    now = time.monotonic()
    cal.step_ballistic_cal(0, first_ang, False, state, now)
    cal._bal_last_veto_mono = now - 2.5
    state.update_turret_telemetry(0, first_ang, False, now)
    assert client.post("/api/site_calibration", json={"action": "ballistic_fire"}, headers=auth_hdr).status_code == 200
    cal.step_ballistic_cal(0, first_ang, False, state, time.monotonic() + 1.0)

    r2 = client.post("/api/site_calibration", json={"action": "ballistic_refire"}, headers=auth_hdr)
    assert r2.status_code == 200
    data = r2.get_json()
    assert data["ok"] is True
    assert data["calibration"]["ballistic_cal"]["state"] == "AIMING"
    assert data["calibration"]["ballistic_cal"]["step_index"] == 0
