"""Tests for unified LoresFrameRing and automatic pre-move visual home re-zeroing."""

import math
import cv2
import numpy as np

from bombardeer_pkg.config import load_config
from bombardeer_pkg.control.home_rezero import VisualHomeRezeroManager, measure_home_shift_mrad
from bombardeer_pkg.hardware.lores_ring import LoresFrameRing
from bombardeer_pkg.state import SystemState


def _make_textured_scene(seed: int = 7, include_bottom_only: bool = False) -> np.ndarray:
    rng = np.random.default_rng(seed)
    img = np.zeros((720, 1280, 3), dtype=np.float32)
    y_min = 520 if include_bottom_only else 40
    for _ in range(45):
        x, y = int(rng.integers(40, 920)), int(rng.integers(y_min, 680))
        r = int(rng.integers(10, 42))
        val = float(rng.uniform(45, 225))
        cv2.circle(img, (x, y), r, (val, val, val), -1)
    img = cv2.GaussianBlur(img, (9, 9), 2.5)
    return np.clip(img, 0, 255).astype(np.uint8)


def _shift_scene_for_turret_drift(ref_img: np.ndarray, drift_pan_mrad: float, drift_tilt_mrad: float, f: float = 540.4) -> np.ndarray:
    dx = f * math.tan(drift_pan_mrad / 1000.0)
    dy = f * math.tan(drift_tilt_mrad / 1000.0)
    M = np.float32([[1.0, 0.0, dx], [0.0, 1.0, dy]])
    return cv2.warpAffine(ref_img, M, (ref_img.shape[1], ref_img.shape[0]), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)


def test_lores_frame_ring_preroll_audit_and_stationary_lookup():
    ring = LoresFrameRing(capacity=5, height=16, width=16)
    for i in range(7):
        frm = np.full((16, 16, 3), i * 10, dtype=np.uint8)
        # Frames 0..4 stationary at home, frame 5 moving, frame 6 away
        pan = 0 if i <= 4 else -100
        mv = i >= 5
        ring.push(frm, capture_mono=10.0 + i * 0.07, pan_cap=pan, tilt_cap=0, hw_moving=mv, is_monochrome=True)

    assert len(ring) == 5
    # Pre-roll returns last 3 in chronological order (frames 4, 5, 6 -> values 40, 50, 60)
    recent = ring.get_recent_frames(3)
    assert [int(f[0, 0, 0]) for f in recent] == [40, 50, 60]

    # Closest audit lookup finds frame 4 (t=10.28)
    matched = ring.get_closest(10.29, max_delta_sec=0.05)
    assert matched is not None and int(matched[0, 0, 0]) == 40
    assert ring.get_closest(12.0, max_delta_sec=0.08) is None

    # Last stationary home lookup skips moving frames 6 and 5, returning frame 4 (value 40)
    entry = ring.get_last_stationary_home(home_tol_mrad=3, max_age_sec=5.0, now_mono=10.5)
    assert entry is not None
    ts, frm_home, is_mono = entry
    assert abs(ts - 10.28) < 1e-6
    assert int(frm_home[0, 0, 0]) == 40
    assert is_mono is True


def test_measure_home_shift_recovers_exact_sign_and_uses_full_vertical_frame():
    # Verify both full scene and bottom-band-only scene (proving no hardcoded porch-rail crop)
    for bottom_only in (False, True):
        ref = _make_textured_scene(11 if not bottom_only else 17, include_bottom_only=bottom_only)
        cur = _shift_scene_for_turret_drift(ref, drift_pan_mrad=-45.0, drift_tilt_mrad=-18.0)
        corr_p, corr_t, score, _, _ = measure_home_shift_mrad(ref, cur, focal_length_720=540.4)
        assert score > 0.90
        assert abs(corr_p - 45.0) < 1.0
        assert abs(corr_t - 18.0) < 1.0


def test_auto_rezero_pulls_pre_move_frame_from_ring_nudges_and_sends_home_zero():
    cfg = load_config(env={})
    state = SystemState(cfg)
    state.update_health(serial_connected=True)
    mgr = state.home_rezero
    ring = LoresFrameRing(capacity=10, height=720, width=1280)
    ref = _make_textured_scene(19)
    t = 100.0

    # 1. Stationary at home -> pushed into unified ring (zero downscaling in manager)
    for _ in range(3):
        ring.push(ref, t, 0, 0, False, True)
        mgr.step(ref, t, 0, 0, 0, 0, False, "ARMED", True, False, False, state, t, lores_ring=ring)
        t += 0.07
    assert mgr.get_status_dict()["state"] == "IDLE"
    assert mgr.get_status_dict()["has_reference"] is False  # Lazy: not frozen until departure

    # 2. Turret departs home -> freezes pre-move frame from ring once
    t += 0.07
    ring.push(ref, t, -200, -50, True, True)
    mgr.step(ref, t, -200, -50, -200, -50, True, "ARMED", True, True, False, state, t, lores_ring=ring)
    assert mgr.get_status_dict()["state"] == "AWAY"
    assert mgr.get_status_dict()["has_reference"] is True

    # 3. Returns to ESP32 (0, 0) with -35 mrad pan, +12 mrad tilt physical slip
    slipped = _shift_scene_for_turret_drift(ref, drift_pan_mrad=-35.0, drift_tilt_mrad=+12.0)
    t += 3.0
    ring.push(slipped, t, 0, 0, False, True)
    mgr.step(slipped, t, 0, 0, 0, 0, False, "ARMED", True, False, False, state, t, lores_ring=ring)
    assert mgr.get_status_dict()["state"] == "SETTLING"

    # 4. After settle delay -> nudges to P(+35, -12)
    t += 0.45
    ring.push(slipped, t, 0, 0, False, True)
    mgr.step(slipped, t, 0, 0, 0, 0, False, "ARMED", True, False, False, state, t, lores_ring=ring)
    assert mgr.get_status_dict()["state"] == "CORRECTING"
    assert mgr.is_motion_owned() is True

    cmds = state.command_bus.drain()
    assert len(cmds) == 1 and cmds[0]["cmd"] == "SETPOINT"
    assert abs(cmds[0]["pan"] - 35) <= 1
    assert abs(cmds[0]["tilt"] - (-12)) <= 1

    # 5. Completes nudge -> camera matches ref -> sends HOME_ZERO ('H')
    p_cmd, t_cmd = cmds[0]["pan"], cmds[0]["tilt"]
    t += 0.4
    mgr.step(ref, t, p_cmd, t_cmd, p_cmd, t_cmd, False, "ARMED", True, False, False, state, t, lores_ring=ring)
    t += 0.45
    mgr.step(ref, t, p_cmd, t_cmd, p_cmd, t_cmd, False, "ARMED", True, False, False, state, t, lores_ring=ring)
    assert mgr.get_status_dict()["state"] == "REZEROING"
    assert any(c["cmd"] == "HOME_ZERO" for c in state.command_bus.drain())

    # 6. ESP32 executes 'H' and reports (0, 0) -> back to IDLE
    t += 0.1
    mgr.step(ref, t, 0, 0, 0, 0, False, "ARMED", True, False, False, state, t, lores_ring=ring)
    st = mgr.get_status_dict()
    assert st["state"] == "IDLE"
    assert st["total_corrections"] == 1
    assert mgr.is_motion_owned() is False


def test_anchor_retention_prevents_subthreshold_random_walk_drift():
    cfg = load_config(env={})
    state = SystemState(cfg)
    state.update_health(serial_connected=True)
    mgr = state.home_rezero
    ring = LoresFrameRing(capacity=10, height=720, width=1280)
    ref = _make_textured_scene(23)
    t = 200.0

    for _ in range(3):
        ring.push(ref, t, 0, 0, False, False)
        mgr.step(ref, t, 0, 0, 0, 0, False, "ON", False, False, False, state, t, lores_ring=ring)
        t += 0.07

    # Excursion 1: -2.0 mrad slip (below 3.0 mrad trigger, >= 1.5 mrad retention)
    t += 0.07
    ring.push(ref, t, -150, 0, True, False)
    mgr.step(ref, t, -150, 0, -150, 0, True, "ON", False, False, False, state, t, lores_ring=ring)
    slip1 = _shift_scene_for_turret_drift(ref, drift_pan_mrad=-2.0, drift_tilt_mrad=0.0)
    t += 2.0
    ring.push(slip1, t, 0, 0, False, False)
    mgr.step(slip1, t, 0, 0, 0, 0, False, "ON", False, False, False, state, t, lores_ring=ring)
    t += 0.45
    ring.push(slip1, t, 0, 0, False, False)
    mgr.step(slip1, t, 0, 0, 0, 0, False, "ON", False, False, False, state, t, lores_ring=ring)
    assert mgr.get_status_dict()["state"] == "IDLE"
    assert mgr.get_status_dict()["anchor_retained"] is True
    assert state.command_bus.drain() == []

    # Excursion 2: another -2.0 mrad slip (total -4.0 mrad vs retained anchor -> triggers correction!)
    t += 5.0
    ring.push(slip1, t, -150, 0, True, False)
    mgr.step(slip1, t, -150, 0, -150, 0, True, "ON", False, False, False, state, t, lores_ring=ring)
    slip2 = _shift_scene_for_turret_drift(ref, drift_pan_mrad=-4.0, drift_tilt_mrad=0.0)
    t += 2.0
    ring.push(slip2, t, 0, 0, False, False)
    mgr.step(slip2, t, 0, 0, 0, 0, False, "ON", False, False, False, state, t, lores_ring=ring)
    t += 0.45
    ring.push(slip2, t, 0, 0, False, False)
    mgr.step(slip2, t, 0, 0, 0, 0, False, "ON", False, False, False, state, t, lores_ring=ring)
    assert mgr.get_status_dict()["state"] == "CORRECTING"
    cmds = state.command_bus.drain()
    assert len(cmds) == 1 and cmds[0]["cmd"] == "SETPOINT"
    assert abs(cmds[0]["pan"] - 4) <= 1


def test_live_target_immediately_preempts_correction():
    cfg = load_config(env={})
    state = SystemState(cfg)
    state.update_health(serial_connected=True)
    mgr = state.home_rezero
    ring = LoresFrameRing(capacity=10, height=720, width=1280)
    ref = _make_textured_scene(31)
    t = 300.0

    for _ in range(3):
        ring.push(ref, t, 0, 0, False, True)
        mgr.step(ref, t, 0, 0, 0, 0, False, "ARMED", True, False, False, state, t, lores_ring=ring)
        t += 0.07
    t += 0.07
    ring.push(ref, t, -300, 0, True, True)
    mgr.step(ref, t, -300, 0, -300, 0, True, "ARMED", True, True, False, state, t, lores_ring=ring)
    slipped = _shift_scene_for_turret_drift(ref, drift_pan_mrad=-40.0, drift_tilt_mrad=0.0)
    t += 2.0
    ring.push(slipped, t, 0, 0, False, True)
    mgr.step(slipped, t, 0, 0, 0, 0, False, "ARMED", True, False, False, state, t, lores_ring=ring)
    t += 0.45
    ring.push(slipped, t, 0, 0, False, True)
    mgr.step(slipped, t, 0, 0, 0, 0, False, "ARMED", True, False, False, state, t, lores_ring=ring)
    assert mgr.is_motion_owned() is True

    # New wildlife target appears mid-correction -> immediately yields control
    t += 0.07
    mgr.step(slipped, t, 15, 0, 15, 0, True, "ARMED", True, True, False, state, t, lores_ring=ring)
    assert mgr.is_motion_owned() is False
    assert mgr.get_status_dict()["state"] == "AWAY"
