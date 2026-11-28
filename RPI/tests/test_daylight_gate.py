"""Unit and integration tests for solar-elevation DaylightSafetyGate, IP auto-location, MotionServo lockout, and Web API."""

import base64
from datetime import datetime, timezone
import json
import threading
import time

from bombardeer_pkg.config import load_config
from bombardeer_pkg.control.ballistics import compute_drag_ballistics
from bombardeer_pkg.control.daylight_gate import (
    DaylightSafetyGate,
    compute_solar_elevation_deg,
    estimate_next_transition_unix,
)
from bombardeer_pkg.control.motion_servo import motion_servoing_worker
from bombardeer_pkg.state import SystemState
from bombardeer_pkg.web.app import create_app

# Reference coordinates: Goshen, VA (37.987 N, -79.498 W)
GOSHEN_LAT = 37.987
GOSHEN_LON = -79.498


def _auth_header(user: str, pw: str) -> dict:
    tok = base64.b64encode(f"{user}:{pw}".encode("utf-8")).decode("ascii")
    return {"Authorization": f"Basic {tok}"}


def test_solar_elevation_matches_november_and_june_goshen_sun_positions():
    # Nov 21, 2026 12:15 PM EST (17:15 UTC) -> solar noon ~ +32 deg
    noon_nov = datetime(2026, 11, 21, 17, 15, 0, tzinfo=timezone.utc)
    e_noon_nov = compute_solar_elevation_deg(noon_nov, GOSHEN_LAT, GOSHEN_LON)
    assert 28.0 < e_noon_nov < 36.0

    # Nov 21, 2026 4:40 PM EST (21:40 UTC, earliest evening deer clip) -> ~ +4 deg (< +6 deg gate)
    dusk_clip = datetime(2026, 11, 21, 21, 40, 12, tzinfo=timezone.utc)
    e_dusk = compute_solar_elevation_deg(dusk_clip, GOSHEN_LAT, GOSHEN_LON)
    assert 0.0 < e_dusk < 6.0

    # Nov 27, 2026 7:02 AM EST (12:02 UTC, latest morning deer clip) -> just below horizon (< +6 deg gate)
    dawn_clip = datetime(2026, 11, 27, 12, 1, 57, tzinfo=timezone.utc)
    e_dawn = compute_solar_elevation_deg(dawn_clip, GOSHEN_LAT, GOSHEN_LON)
    assert -5.0 < e_dawn < 2.0

    # Nov 21, 2026 4:30 AM EST (09:30 UTC, peak deer activity) -> deep night (< -25 deg)
    night_clip = datetime(2026, 11, 21, 9, 30, 0, tzinfo=timezone.utc)
    assert compute_solar_elevation_deg(night_clip, GOSHEN_LAT, GOSHEN_LON) < -25.0

    # June 21, 2026 1:20 PM EDT (17:20 UTC, summer solstice noon) -> high sun (~ +75 deg)
    noon_jun = datetime(2026, 6, 21, 17, 20, 0, tzinfo=timezone.utc)
    e_noon_jun = compute_solar_elevation_deg(noon_jun, GOSHEN_LAT, GOSHEN_LON)
    assert 70.0 < e_noon_jun < 78.0

    # Next transition from Nov solar noon should land near 4:25-4:40 PM EST (21:25-21:40 UTC)
    next_ts = estimate_next_transition_unix(noon_nov, GOSHEN_LAT, GOSHEN_LON, 6.0)
    assert next_ts is not None
    next_dt = datetime.fromtimestamp(next_ts, tz=timezone.utc)
    assert next_dt.hour == 21 and 15 <= next_dt.minute <= 45


def test_daylight_gate_config_override_precedence_and_auto_locate_cache(tmp_path):
    # 1. Explicit config.yaml lat/lon takes precedence and never invokes IP geolocation
    cfg = load_config(env={})
    cfg.base_dir = str(tmp_path)
    cfg.daylight.latitude = GOSHEN_LAT
    cfg.daylight.longitude = GOSHEN_LON
    geo_calls = []

    noon_utc = datetime(2026, 11, 28, 17, 0, 0, tzinfo=timezone.utc)
    gate = DaylightSafetyGate(
        cfg,
        cache_path=str(tmp_path / "site_location.json"),
        clock_fn=lambda: noon_utc,
        geolocate_fn=lambda: (geo_calls.append(1), (0.0, 0.0, "Wrong"))[1],
    )
    assert gate.resolve_location_once() is True
    assert geo_calls == []
    st = gate.evaluate(force=True)
    assert st.location_source == "CONFIG"
    assert st.live_fire_allowed is False
    assert st.daylight_standby is True
    assert st.reason == "DAYLIGHT_LOCKOUT"

    # 2. Without config override, auto-locate resolves, persists site_location.json, and reloads as CACHED
    cfg2 = load_config(env={})
    cfg2.base_dir = str(tmp_path)
    cache_file = tmp_path / "site_location.json"
    night_utc = datetime(2026, 11, 28, 9, 30, 0, tzinfo=timezone.utc)
    gate2 = DaylightSafetyGate(
        cfg2,
        cache_path=str(cache_file),
        clock_fn=lambda: night_utc,
        geolocate_fn=lambda: (GOSHEN_LAT, GOSHEN_LON, "Goshen, Virginia"),
    )
    # Before lookup completes, unresolved location fails safe
    st_pre = gate2.evaluate(force=True)
    assert st_pre.live_fire_allowed is False
    assert st_pre.reason == "LOCATION_UNKNOWN"

    assert gate2.resolve_location_once() is True
    st_post = gate2.evaluate(force=True)
    assert st_post.location_source == "AUTO_IP"
    assert st_post.location_label == "Goshen, Virginia"
    assert st_post.live_fire_allowed is True
    assert st_post.reason == "NIGHT_ACTIVE"
    assert cache_file.exists()

    # Reboot offline: loads CACHED coordinates immediately without needing internet
    gate3 = DaylightSafetyGate(
        cfg2,
        cache_path=str(cache_file),
        clock_fn=lambda: night_utc,
        geolocate_fn=lambda: None,
    )
    st_cached = gate3.evaluate(force=True)
    assert st_cached.location_source == "CACHED"
    assert st_cached.live_fire_allowed is True


def test_daylight_gate_fails_safe_on_unsynced_clock_and_allows_disable(tmp_path):
    cfg = load_config(env={})
    cfg.base_dir = str(tmp_path)
    cfg.daylight.latitude = GOSHEN_LAT
    cfg.daylight.longitude = GOSHEN_LON

    # Unsynced Pi clock (e.g. 1970 or 2020) must fail safe while enabled
    bad_clock = datetime(2020, 1, 1, 3, 0, 0, tzinfo=timezone.utc)
    gate = DaylightSafetyGate(cfg, cache_path=str(tmp_path / "loc.json"), clock_fn=lambda: bad_clock)
    st = gate.evaluate(force=True)
    assert st.live_fire_allowed is False
    assert st.daylight_standby is True
    assert st.reason == "CLOCK_UNSYNCED"

    # Disabling night_only_arm lifts the lockout immediately
    gate.set_enabled(False)
    st_off = gate.evaluate(force=True)
    assert st_off.live_fire_allowed is True
    assert st_off.daylight_standby is False
    assert st_off.reason == "DISABLED"


def test_motion_servo_blocks_armed_fire_in_daylight_and_resumes_at_dusk(tmp_path):
    """
    Option B Night-Armed Standby:
      - In ARMED mode at solar noon, turret tracks cleanly but hard-blocks TRIGGER 1.
      - In CALIBRATE (1-SHOT) mode at solar noon, daytime test fire is still allowed.
      - At night (< +6 deg), ARMED mode fires normally.
    """
    cfg = load_config(env={"BOMBARDEER_USER": "ben", "BOMBARDEER_PASS": "StrongPass!2026"})
    cfg.base_dir = str(tmp_path)
    cfg.control.motion_loop_interval_sec = 0.005
    cfg.daylight.latitude = GOSHEN_LAT
    cfg.daylight.longitude = GOSHEN_LON
    _, drop_mrad, _, _ = compute_drag_ballistics(15.0, -50.0, 0.0, 0.0, cfg.ballistics)
    aim_tilt = -50.0 - drop_mrad - cfg.optics.tilt_calibration_trim_mrad

    def _run_servo_case(mode: str, utc_time: datetime):
        state = SystemState(cfg)
        state.daylight_gate = DaylightSafetyGate(
            cfg, cache_path=str(tmp_path / "loc.json"), clock_fn=lambda: utc_time
        )
        trig_events = []
        orig_trig = state.command_bus.request_trigger
        state.command_bus.request_trigger = lambda v, pulse_len=None, timestamp_mono=None: (
            trig_events.append(v),
            orig_trig(v, pulse_len=pulse_len, timestamp_mono=timestamp_mono),
        )
        now = time.monotonic()
        state.update_health(serial_connected=True, npu_latency_ms=110.0)
        state.update_turret_telemetry(100, -50, False, now)
        state.set_turret_mode(mode, primed=(mode == "CALIBRATE"))
        state.target_filter.update_measurement(100.0, aim_tilt, now - 0.05)
        state.set_primary_target({
            "center": (640, 360),
            "box": [610, 340, 670, 380],
            "score": 0.92,
            "area": 2400,
            "range_m": 15.0,
            "capture_mono": now - 0.05,
            "last_seen_mono": now - 0.01,
        })
        t = threading.Thread(target=motion_servoing_worker, args=(cfg, state), daemon=True)
        t.start()
        time.sleep(0.06)
        state.shutdown_event.set()
        t.join(timeout=1.0)
        return trig_events

    noon_utc = datetime(2026, 11, 28, 17, 15, 0, tzinfo=timezone.utc)
    night_utc = datetime(2026, 11, 28, 9, 30, 0, tzinfo=timezone.utc)

    # 1. ARMED at solar noon -> hard-blocked (Night-Armed Standby)
    assert not any(v == 1 for v in _run_servo_case("ARMED", noon_utc))

    # 2. CALIBRATE (1-SHOT) at solar noon -> still permitted for daytime zeroing
    assert any(v == 1 for v in _run_servo_case("CALIBRATE", noon_utc))

    # 3. ARMED at night -> live fire engages automatically
    assert any(v == 1 for v in _run_servo_case("ARMED", night_utc))


def test_web_api_exposes_armed_night_schedule_substate_and_toggle(tmp_path):
    cfg = load_config(env={"BOMBARDEER_USER": "ben", "BOMBARDEER_PASS": "StrongPass!2026"})
    cfg.base_dir = str(tmp_path)
    cfg.daylight.latitude = GOSHEN_LAT
    cfg.daylight.longitude = GOSHEN_LON

    noon_utc = datetime(2026, 11, 28, 17, 15, 0, tzinfo=timezone.utc)
    state = SystemState(cfg)
    state.daylight_gate = DaylightSafetyGate(
        cfg, cache_path=str(tmp_path / "loc.json"), clock_fn=lambda: noon_utc
    )
    client = create_app(cfg, state).test_client()
    hdrs = _auth_header("ben", "StrongPass!2026")

    # Arming during daylight enters ARMED with armed_substate == "NIGHT_SCHEDULE"
    assert client.post("/api/mode", json={"mode": "ON"}, headers=hdrs).status_code == 200
    r_arm = client.post("/api/mode", json={"mode": "ARMED"}, headers=hdrs)
    assert r_arm.status_code == 200
    body = r_arm.get_json()
    assert body["mode"] == "ARMED"
    assert body["armed_substate"] == "NIGHT_SCHEDULE"
    assert body["daylight_gate"]["daylight_standby"] is True
    assert body["daylight_gate"]["reason"] == "DAYLIGHT_LOCKOUT"

    # /api/health mirrors armed_substate and daylight_gate
    h_body = client.get("/api/health", headers=hdrs).get_json()
    assert h_body["armed_substate"] == "NIGHT_SCHEDULE"
    assert h_body["daylight_gate"]["enabled"] is True

    # Toggling night_only_arm=False transitions immediately to armed_substate == "LIVE"
    r_tog = client.post("/api/mode", json={"night_only_arm": False}, headers=hdrs)
    assert r_tog.status_code == 200
    t_body = r_tog.get_json()
    assert t_body["mode"] == "ARMED"
    assert t_body["armed_substate"] == "LIVE"
    assert t_body["daylight_gate"]["enabled"] is False


def test_web_console_html_includes_night_schedule_badge_and_toggle(tmp_path):
    cfg = load_config(env={"BOMBARDEER_USER": "ben", "BOMBARDEER_PASS": "StrongPass!2026"})
    cfg.base_dir = str(tmp_path)
    state = SystemState(cfg)
    client = create_app(cfg, state).test_client()
    hdrs = _auth_header("ben", "StrongPass!2026")

    r = client.get("/", headers=hdrs)
    assert r.status_code == 200
    html = r.get_data(as_text=True)
    assert "btnNightGate" in html
    assert "toggleNightOnlyArm" in html
    assert "ARMED (NIGHT SCHEDULE)" in html
    assert "daylightMeta" in html
