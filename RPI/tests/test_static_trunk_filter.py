"""Regression tests for appearance-verified static tree-trunk filter and skinny-pole guard."""

import base64
import time

import cv2
import numpy as np

from bombardeer_pkg.config import load_config
from bombardeer_pkg.hardware.lores_ring import LoresFrameRing
from bombardeer_pkg.perception.hailo_detector import HailoWildlifeDetector
from bombardeer_pkg.perception.mdv6_decoder import MDV6Decoder1280
from bombardeer_pkg.state import SystemState


def _make_yard_frame_with_trunk(seed: int = 7) -> np.ndarray:
    """Synthesizes a 1280x720 daylight yard scene with a textured tree trunk at [264, 336, 282, 366]."""
    rng = np.random.default_rng(seed)
    frame = np.full((720, 1280, 3), (135, 130, 145), dtype=np.uint8)
    frame[:280, :] = (210, 215, 212)  # overcast sky
    # Textured dark bark trunk at [264, 300, 282, 368]
    bark = rng.integers(35, 85, size=(68, 18, 1), dtype=np.uint8)
    frame[300:368, 264:282, :] = np.repeat(bark, 3, axis=2)
    # Add distinctive horizontal bark bands + grass transition at base
    frame[366:376, 250:296, :] = (110, 125, 115)
    frame[340:345, 264:282, :] = (25, 25, 28)
    frame[352:356, 264:282, :] = (95, 90, 92)
    return frame


def _make_state(tmp_path):
    cfg = load_config(base_dir=str(tmp_path), env={"BOMBARDEER_PASS": "secret_pass_123"})
    state = SystemState(cfg)
    state.update_health(serial_connected=True, hailo_available=True)
    state.update_turret_telemetry(0, 0, False, time.monotonic())
    return cfg, state


def test_skinny_person_not_unconditionally_dropped_in_decoder():
    """
    Safety invariant (Gap #3 fix): narrow/partially-occluded PERSON detections (e.g.
    10x47 px, AR=4.70) must NOT be unconditionally dropped in MDV6Decoder1280.
    They remain active vetoes unless explicitly suppressed by the appearance-verified
    static trunk filter upstream.
    """
    cfg = load_config(env={})
    dec = MDV6Decoder1280(cfg.camera, cfg.optics, cfg.wildlife)

    veto_acc = {
        "boxes": [[616, 325, 10, 47]],  # xywh -> AR = 4.70
        "scores": [0.50],
        "meta": [("PERSON", 0.50)],
    }
    anim_acc = {
        "boxes": [[540, 355, 22, 18]],
        "scores": [0.74],
        "probs": [(0.74, 0.0, 0.0)],
    }
    dets, dbg = dec.finalize_sweep(veto_acc, anim_acc)
    assert dets == []
    assert len(dbg["veto_boxes"]) == 1
    assert dbg["suppressed_trunks"] == []
    assert len(dbg["veto_deferred_animals"]) == 1


def test_decoder_defers_animals_when_veto_present_for_upstream_trunk_check():
    """finalize_sweep still returns [] on normal PERSON veto (backwards compatible) while populating veto_deferred_animals."""
    cfg = load_config(env={})
    dec = MDV6Decoder1280(cfg.camera, cfg.optics, cfg.wildlife)

    veto_acc = {
        "boxes": [[264, 336, 18, 30]],  # AR=1.67, not skinny
        "scores": [0.64],
        "meta": [("PERSON", 0.64)],
    }
    anim_acc = {
        "boxes": [[540, 355, 26, 20]],
        "scores": [0.74],
        "probs": [(0.74, 0.01, 0.0)],
    }
    dets, dbg = dec.finalize_sweep(veto_acc, anim_acc)
    assert dets == []
    assert len(dbg["veto_boxes"]) == 1
    assert len(dbg["veto_deferred_animals"]) == 1
    assert any("SCENE_VETO:PERSON" in r["reason"] for r in dbg["rejected_animals"])


def test_static_trunk_learn_suppress_and_real_person_bypass(tmp_path):
    """
    End-to-end safety verification:
      1. Learn trunk at [264, 336, 282, 366] during clear-yard trunk scan & persist to JSON.
      2. Unchanged trunk (even with 1-2px jitter) is suppressed.
      3. Real person stepping in front of the same trunk breaks patch correlation -> VETO FIRES.
      4. High-confidence PERSON (>=0.80), VEHICLE, monochrome/night, and Walk/Impact cal NEVER suppress.
    """
    cfg, state = _make_state(tmp_path)
    cal = state.site_calibration
    frame_empty = _make_yard_frame_with_trunk()
    trunk_box = [264, 336, 282, 366]
    trunk_veto = [{"class": "PERSON", "score": 0.64, "box": trunk_box}]

    # 1. Start scan, ingest trunk, complete scan -> persisted
    ok, _ = cal.start_trunk_scan(state, duration_sec=3.0)
    assert ok and cal.is_trunk_scan_active()
    n_rec = cal.ingest_trunk_scan_detections(trunk_veto, frame_empty, 0.0, 0.0, False, time.monotonic())
    assert n_rec == 1
    cal.step_trunk_scan(time.monotonic() + 5.0, state=state)
    assert not cal.is_trunk_scan_active()
    assert cal.get_status_dict()["static_trunk_count"] == 1

    # Reload from disk to verify persistence
    cal_reloaded = type(cal)(cfg, cal_path=cal.cal_path)
    assert cal_reloaded.get_status_dict()["static_trunk_count"] == 1

    # 2. Unchanged trunk (with slight 1px shift) -> SUPPRESSED
    jitter_veto = [{"class": "PERSON", "score": 0.60, "box": [265, 335, 283, 365]}]
    active, supp = cal_reloaded.filter_static_trunk_vetoes(jitter_veto, frame_empty, 0.0, 0.0, is_monochrome=False)
    assert active == []
    assert len(supp) == 1
    assert supp[0]["reason"].startswith("STATIC_TRUNK(")

    # 3. Real person steps in front of that exact trunk -> appearance changes -> VETO ACTIVE
    frame_with_person = frame_empty.copy()
    cv2.rectangle(frame_with_person, (262, 332), (284, 368), (230, 225, 220), -1)  # bright jacket covering trunk
    active_p, supp_p = cal_reloaded.filter_static_trunk_vetoes(trunk_veto, frame_with_person, 0.0, 0.0, is_monochrome=False)
    assert len(active_p) == 1
    assert supp_p == []

    # 4a. High-confidence PERSON (>=0.80) NEVER suppressed
    hi_veto = [{"class": "PERSON", "score": 0.82, "box": trunk_box}]
    active_hi, supp_hi = cal_reloaded.filter_static_trunk_vetoes(hi_veto, frame_empty, 0.0, 0.0, is_monochrome=False)
    assert len(active_hi) == 1 and supp_hi == []

    # 4b. VEHICLE NEVER suppressed
    veh_veto = [{"class": "VEHICLE", "score": 0.45, "box": trunk_box}]
    active_v, supp_v = cal_reloaded.filter_static_trunk_vetoes(veh_veto, frame_empty, 0.0, 0.0, is_monochrome=False)
    assert len(active_v) == 1 and supp_v == []

    # 4c. Monochrome/night frame fails safe (never suppresses daylight-learned trunk)
    active_m, supp_m = cal_reloaded.filter_static_trunk_vetoes(trunk_veto, frame_empty, 0.0, 0.0, is_monochrome=True)
    assert len(active_m) == 1 and supp_m == []

    # 4d. Bypassed during Walk Cal
    cal_reloaded._walk_active = True
    active_w, supp_w = cal_reloaded.filter_static_trunk_vetoes(trunk_veto, frame_empty, 0.0, 0.0, is_monochrome=False)
    assert len(active_w) == 1 and supp_w == []


def test_hailo_detector_restores_deer_when_trunk_veto_suppressed(tmp_path):
    """Full HailoWildlifeDetector._drain_results() test restoring a deferred deer when trunk veto is verified static."""
    cfg, state = _make_state(tmp_path)
    cal = state.site_calibration
    frame_empty = _make_yard_frame_with_trunk()
    trunk_box = [264, 336, 282, 366]

    # Learn trunk
    cal.start_trunk_scan(state, duration_sec=3.0)
    cal.ingest_trunk_scan_detections([{"class": "PERSON", "score": 0.64, "box": trunk_box}], frame_empty, 0.0, 0.0, False, time.monotonic())
    cal.step_trunk_scan(time.monotonic() + 5.0, state=state)

    # Create detector without spawning real Hailo NPU worker
    det = HailoWildlifeDetector.__new__(HailoWildlifeDetector)
    det.cfg = cfg
    det.state = state
    det._lock = cal._lock
    det._latest_detections = []
    det._latest_debug_info = {"veto_boxes": [], "rejected_animals": []}
    det._latest_capture_mono = 0.0
    det._npu_latency_ms = 0.0
    det._npu_fps = 0.0
    det._npu_scan_mode = "IDLE"
    det._active = True
    det._track_miss_streak = 0
    det._in_flight_jobs = 1
    det._min_valid_capture_mono = 0.0
    det._restart_count = 0
    from collections import deque
    cap_mono = time.monotonic()
    det._pending_jobs = deque([(cap_mono, False)])

    ring = LoresFrameRing(capacity=4, height=720, width=1280)
    ring.push(frame_empty, capture_mono=cap_mono, pan_cap=0, tilt_cap=0, hw_moving=False, is_monochrome=False)
    det.set_lores_ring(ring)

    deer_cand = {
        "box": [540, 355, 575, 385],
        "center": (557.5, 373.0),
        "score": 0.74,
        "probs": (0.74, 0.0, 0.0),
        "area": 1050.0,
        "range_m": 17.0,
        "id": 1,
        "label": "ANIMAL 74%",
    }
    fake_dbg = {
        "veto_boxes": [{"class": "PERSON", "score": 0.64, "box": trunk_box}],
        "rejected_animals": [{"reason": "SCENE_VETO:PERSON(0.64)", "box": deer_cand["box"], "probs": deer_cand["probs"]}],
        "veto_deferred_animals": [deer_cand],
    }

    class _FakePipe:
        def __init__(self, item):
            self._items = [item]
        def poll(self):
            return len(self._items) > 0
        def recv(self):
            return self._items.pop(0)

    det._res_rx = _FakePipe(([], fake_dbg, cap_mono, 110.0, 7.0, "SCAN-12MP", False, False))
    det._drain_results(fallback_is_monochrome=False)

    assert len(det._latest_detections) == 1
    assert det._latest_debug_info["veto_boxes"] == []
    assert len(det._latest_debug_info["suppressed_trunks"]) == 1
    assert det._latest_debug_info["rejected_animals"] == []


def test_web_api_trunk_scan_and_clear(tmp_path):
    """POST /api/site_calibration supports trunk_scan_start and trunk_clear."""
    from bombardeer_pkg.web.app import create_app
    cfg, state = _make_state(tmp_path)
    app = create_app(cfg, state)
    client = app.test_client()
    auth_hdr = {
        "Authorization": "Basic " + base64.b64encode(f"{cfg.web.auth_user}:{cfg.web.auth_pass}".encode()).decode()
    }

    r1 = client.post("/api/site_calibration", json={"action": "trunk_scan_start", "duration_sec": 3.0}, headers=auth_hdr)
    assert r1.status_code == 200
    d1 = r1.get_json()
    assert d1["ok"] is True
    assert d1["calibration"]["trunk_scan_active"] is True

    r2 = client.post("/api/site_calibration", json={"action": "trunk_clear"}, headers=auth_hdr)
    assert r2.status_code == 200
    d2 = r2.get_json()
    assert d2["ok"] is True
    assert d2["calibration"]["static_trunk_count"] == 0
def test_multi_patch_bank_diversity_cap_and_legacy_migration(tmp_path):
    """
    Re-running Learn Trunks under different lighting (overcast, sunny shadow, snow)
    stores up to 4 diverse patches per trunk without duplicating identical frames,
    and reloads legacy single-patch JSON entries cleanly.
    """
    cfg, state = _make_state(tmp_path)
    cal = state.site_calibration
    trunk_box = [264, 336, 282, 366]
    trunk_veto = [{"class": "PERSON", "score": 0.60, "box": trunk_box}]

    frame_overcast = _make_yard_frame_with_trunk(seed=7)

    # Sunny frame: strong diagonal shadow across top half of trunk + brighter lawn
    frame_sunny = frame_overcast.copy()
    frame_sunny[300:348, 250:296] = np.clip(frame_sunny[300:348, 250:296].astype(np.int32) + 55, 0, 255).astype(np.uint8)
    frame_sunny[348:376, 250:296] = (frame_sunny[348:376, 250:296].astype(np.float32) * 0.45).astype(np.uint8)

    # Snow frame: bright white snow piled on left side of trunk & ground (wind-driven snow on bark)
    frame_snow = frame_overcast.copy()
    frame_snow[300:380, 240:273] = 238
    frame_snow[358:385, 240:305] = 238

    now = time.monotonic()
    # Scan 1 (overcast): ingest identical frame twice -> bank stays at 1 (no duplicate slot waste)
    cal.start_trunk_scan(state, duration_sec=3.0)
    cal.ingest_trunk_scan_detections(trunk_veto, frame_overcast, 0.0, 0.0, False, now)
    cal.ingest_trunk_scan_detections(trunk_veto, frame_overcast, 0.0, 0.0, False, now + 0.5)
    cal.step_trunk_scan(now + 5.0, state=state)
    assert len(cal.data.static_trunk_masks) == 1
    assert len(cal.data.static_trunk_masks[0]["patches_b64"]) == 1

    # Scan 2 (sunny) & Scan 3 (snow): each adds a diverse patch to the same trunk's bank
    cal.start_trunk_scan(state, duration_sec=3.0)
    cal.ingest_trunk_scan_detections(trunk_veto, frame_sunny, 0.0, 0.0, False, now + 10.0)
    cal.step_trunk_scan(now + 15.0, state=state)
    assert len(cal.data.static_trunk_masks) == 1
    assert len(cal.data.static_trunk_masks[0]["patches_b64"]) == 2

    cal.start_trunk_scan(state, duration_sec=3.0)
    cal.ingest_trunk_scan_detections(trunk_veto, frame_snow, 0.0, 0.0, False, now + 20.0)
    cal.step_trunk_scan(now + 25.0, state=state)
    assert len(cal.data.static_trunk_masks) == 1
    assert len(cal.data.static_trunk_masks[0]["patches_b64"]) == 3

    # Reload from disk (wiping RAM working patches) -> matches all 3 lighting conditions from persisted bank
    cal_reloaded = type(cal)(cfg, cal_path=cal.cal_path)
    assert len(cal_reloaded.data.static_trunk_masks[0]["patches_b64"]) == 3
    for fr in (frame_overcast, frame_sunny, frame_snow):
        active, supp = cal_reloaded.filter_static_trunk_vetoes(trunk_veto, fr, 0.0, 0.0, is_monochrome=False, mono_now=100.0)
        assert active == [] and len(supp) == 1

    # Verify legacy single-patch JSON (without patches_b64) migrates cleanly on load
    import json
    with open(cal.cal_path, "r", encoding="utf-8") as fh:
        raw = json.load(fh)
    raw["static_trunk_masks"][0].pop("patches_b64", None)
    with open(cal.cal_path, "w", encoding="utf-8") as fh:
        json.dump(raw, fh)
    cal_legacy = type(cal)(cfg, cal_path=cal.cal_path)
    assert len(cal_legacy.data.static_trunk_masks[0]["patches_b64"]) == 1


def test_gradual_drift_ram_refresh_tracks_lighting_without_moving_turret_and_freezes_on_person(tmp_path):
    """
    Hybrid gradual-drift verification:
      1. Passive refresh_visible_trunk_patches() tracks smooth daylight lighting drift
         over time with ZERO turret/camera movement commands.
      2. Even after lighting drifts below 0.80 vs. the original anchor, the RAM working
         patch still matches and suppresses the static trunk.
      3. A sudden person stepping in front of the trunk immediately drops correlation,
         freezes RAM refresh (never absorbs the person), and fires the PERSON veto.
      4. Volatile RAM drift is never written to site_calibration.json.
    """
    cfg, state = _make_state(tmp_path)
    cal = state.site_calibration
    trunk_box = [264, 336, 282, 366]
    trunk_veto = [{"class": "PERSON", "score": 0.60, "box": trunk_box}]

    frame_t0 = _make_yard_frame_with_trunk(seed=7)
    # Build a target afternoon-shadow frame whose lighting differs substantially from frame_t0
    # (shadow band sweeps across lower half while upper half brightens)
    frame_end = frame_t0.copy().astype(np.float32)
    # Strong afternoon sun/shadow shift: left side sunlit, right side in deep shadow
    xs = np.linspace(1.0, -1.0, 70, dtype=np.float32)[None, :, None]
    ys = np.linspace(1.0, -1.0, 80, dtype=np.float32)[:, None, None]
    frame_end[300:380, 240:310, :] = np.clip(frame_end[300:380, 240:310, :] + 95.0 * xs + 65.0 * ys, 0, 255)
    frame_end = frame_end.astype(np.uint8)

    # Learn trunk at t0
    t0 = time.monotonic()
    cal.start_trunk_scan(state, duration_sec=2.0)
    cal.ingest_trunk_scan_detections(trunk_veto, frame_t0, 0.0, 0.0, False, t0)
    cal.step_trunk_scan(t0 + 4.0, state=state)
    state.command_bus.drain()

    saved_bank_before = list(cal.data.static_trunk_masks[0]["patches_b64"])

    # Confirm raw jump from t0 -> frame_end fails direct anchor match (needs gradual drift)
    cal_no_drift = type(cal)(cfg, cal_path=cal.cal_path)
    act_direct, _ = cal_no_drift.filter_static_trunk_vetoes(trunk_veto, frame_end, 0.0, 0.0, is_monochrome=False, mono_now=t0 + 50.0)
    assert len(act_direct) == 1, "Expected end-of-day lighting to differ enough from t0 to test gradual drift"

    # Simulate smooth daylight progression over 14 steps (every 35s) with turret stationary at (0,0)
    t_now = t0 + 40.0
    total_refreshes = 0
    for step in range(1, 15):
        frac = step / 14.0
        fr_step = cv2.addWeighted(frame_t0, 1.0 - frac, frame_end, frac, 0.0)
        n_ref = cal.refresh_visible_trunk_patches(
            frame_lores=fr_step,
            pan_cap=0.0,
            tilt_cap=0.0,
            hw_moving=False,
            is_monochrome=False,
            has_target=False,
            has_active_veto=False,
            mono_now=t_now,
        )
        total_refreshes += n_ref
        t_now += 35.0

    assert total_refreshes >= 10
    # Zero turret commands were ever issued
    assert state.command_bus.drain() == []
    # Persisted bank was NOT mutated by volatile RAM drift
    assert cal.data.static_trunk_masks[0]["patches_b64"] == saved_bank_before

    # Now at frame_end, the gradually-drifted RAM working patch still suppresses the static trunk
    act_after, supp_after = cal.filter_static_trunk_vetoes(
        trunk_veto, frame_end, 0.0, 0.0, is_monochrome=False, mono_now=t_now
    )
    assert act_after == [] and len(supp_after) == 1

    # Now a real person steps in front of the trunk -> step-change freezes refresh & triggers PERSON veto!
    frame_person = frame_end.copy()
    cv2.rectangle(frame_person, (260, 330), (286, 370), (235, 230, 225), -1)
    work_before = cal._trunk_working_patches[0].copy()
    n_ref_person = cal.refresh_visible_trunk_patches(
        frame_lores=frame_person,
        pan_cap=0.0,
        tilt_cap=0.0,
        hw_moving=False,
        is_monochrome=False,
        has_target=False,
        has_active_veto=False,
        mono_now=t_now + 60.0,
    )
    assert n_ref_person == 0
    assert np.array_equal(cal._trunk_working_patches[0], work_before)
    act_p, supp_p = cal.filter_static_trunk_vetoes(
        trunk_veto, frame_person, 0.0, 0.0, is_monochrome=False, mono_now=t_now + 65.0
    )
    assert len(act_p) == 1 and supp_p == []
def test_trunk_scan_default_duration_is_16_seconds(tmp_path):
    """Default Learn Trunks scan duration should be 16.0 seconds."""
    cfg, state = _make_state(tmp_path)
    cal = state.site_calibration
    assert cal.TRUNK_SCAN_DURATION_SEC == 16.0
    t0 = time.monotonic()
    ok, _ = cal.start_trunk_scan(state)
    assert ok
    st = cal.get_status_dict()
    assert st["trunk_scan_active"] is True
    assert 14.5 <= st["trunk_scan_remaining_sec"] <= 16.2
    cal.step_trunk_scan(t0 + 17.0, state=state)
    assert cal.get_status_dict()["trunk_scan_active"] is False
