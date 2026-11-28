"""Tests for inverse-variance range fusion, Walk-Test box-padding compensation, and click-to-pin landmark anchors."""

import base64
import math

from bombardeer_pkg.config import load_config
from bombardeer_pkg.control.ballistics import evaluate_ground_plane
from bombardeer_pkg.control.site_calibration import DEFAULT_OPERATOR_HEIGHT_M, SiteCalibrationManager
from bombardeer_pkg.state import SystemState
from bombardeer_pkg.web.app import create_app


def _auth_header(user: str, pw: str) -> dict:
    tok = base64.b64encode(f"{user}:{pw}".encode("utf-8")).decode("ascii")
    return {"Authorization": f"Basic {tok}"}


def test_inverse_variance_fusion_trusts_ground_close_and_shifts_to_stadia_far():
    """
    With a 25 mrad slope error, close-range targets (8m) should remain tightly
    anchored to r_ground (>85% weight), while far targets (45m) shift weight
    toward stadia_range_m to damp 1/theta^2 slope amplification.
    """
    cfg = load_config(env={})
    cfg.optics.camera_mount_height_m = 2.26
    cfg.optics.ground_slope_mrad = -25.0  # 25 mrad uphill error on a flat yard (true slope = 0)
    f = cfg.optics.focal_length_px
    oc_y = cfg.camera.optical_center[1]

    # Close deer at true 8.0m (true feet dep = asin(2.26/8.0) = 286.4 mrad)
    y_feet_8 = int(round(oc_y + f * math.tan(math.asin(2.26 / 8.0))))
    ok_8, _, r_fused_8 = evaluate_ground_plane(
        [600, y_feet_8 - 64, 660, y_feet_8], 0.0, stadia_range_m=10.5, max_animal_height_m=1.85,
        cam=cfg.camera, optics=cfg.optics, use_ground_range=True,
    )
    assert ok_8
    # At 8m, ground weight is ~0.95 -> fused range stays close to r_ground (~7.4m), not pulled to 10.5m stadia
    assert r_fused_8 < 7.9

    # Far deer at true 45.0m (true feet dep = asin(2.26/45.0) = 50.2 mrad; with -25mrad slope error, r_ground ~ 30.1m)
    y_feet_45 = int(round(oc_y + f * math.tan(math.asin(2.26 / 45.0))))
    ok_45, _, r_fused_45 = evaluate_ground_plane(
        [620, y_feet_45 - 12, 650, y_feet_45], 0.0, stadia_range_m=45.0, max_animal_height_m=1.85,
        cam=cfg.camera, optics=cfg.optics, use_ground_range=True,
    )
    assert ok_45
    # Old static 70/30 blend gave ~34.6m; inverse-variance fusion shifts toward stadia (>37.0m)
    assert r_fused_45 > 37.0


def test_walk_test_box_padding_compensation_reduces_uphill_slope_bias(tmp_path):
    """Padded PERSON detections (+2.5 px top/bottom) should not bias ground_slope strongly uphill."""
    cfg = load_config(env={})
    cfg.base_dir = str(tmp_path)
    state = SystemState(cfg)
    cal = SiteCalibrationManager(cfg, cal_path=str(tmp_path / "site_calibration.json"), auto_boot_sweep=False)
    cal.start_walk_test(state, operator_height_m=DEFAULT_OPERATOR_HEIGHT_M)

    true_h = 2.26
    true_slope_mrad = 4.0
    s = true_slope_mrad / 1000.0
    f = cfg.optics.focal_length_px
    oc_y = cfg.camera.optical_center[1]

    for idx, z_w in enumerate([6.0, 8.0, 10.0, 12.5, 15.0, 18.0, 21.0, 24.0, 16.0, 11.0]):
        yf = oc_y + f * ((true_h + z_w * math.tan(s)) / z_w) + 2.5
        yh = oc_y + f * ((true_h + z_w * math.tan(s) - DEFAULT_OPERATOR_HEIGHT_M) / z_w) - 2.5
        bw = (yf - yh) * 0.34
        cal.ingest_walk_test_detections(
            [{"class": "PERSON", "score": 0.92, "box": [640 - 0.5 * bw, yh, 640 + 0.5 * bw, yf]}],
            tilt_at_cap=0.0,
            eff_capture_mono=20.0 + idx * 0.5,
            state=state,
        )

    ok, _ = cal.finish_walk_test(state)
    assert ok is True
    assert abs(cal.data.camera_mount_height_m - true_h) < 0.08
    assert abs(cal.data.ground_slope_mrad - true_slope_mrad) < 4.5


def test_landmark_pin_locks_far_slope_persists_and_works_via_web_api(tmp_path):
    """Click-to-pin a 40 yd (36.58 m) landmark locks slope accurately, persists, and renders in Web UI."""
    cfg = load_config(env={"BOMBARDEER_USER": "ben", "BOMBARDEER_PASS": "StrongPass!2026"})
    cfg.base_dir = str(tmp_path)
    state = SystemState(cfg)
    cal_path = str(tmp_path / "site_calibration.json")
    state.site_calibration = SiteCalibrationManager(cfg, cal_path=cal_path, auto_boot_sweep=False)
    state.site_calibration.data.camera_mount_height_m = 2.26
    state.site_calibration.data.ground_slope_mrad = -30.0
    state.site_calibration.data.metric_source = "WALK_TEST"

    client = create_app(cfg, state).test_client()
    hdrs = _auth_header("ben", "StrongPass!2026")

    # True flat-ish yard (slope = +4.0 mrad) at 40 yards (36.576 m):
    r_pin = 40.0 * 0.9144
    true_slope_rad = 0.004
    tan_dep_pin = math.tan(true_slope_rad) + (2.26 / r_pin)
    y_pin = cfg.camera.optical_center[1] + cfg.optics.focal_length_px * tan_dep_pin

    r_post = client.post(
        "/api/site_calibration",
        json={"action": "pin_landmark", "x_720": 420.0, "y_720": y_pin, "range_m": r_pin},
        headers=hdrs,
    )
    assert r_post.status_code == 200
    body = r_post.get_json()
    assert body["ok"] is True
    assert abs(body["calibration"]["ground_slope_mrad"] - 4.0) < 0.6
    assert body["calibration"]["landmark_pin"]["range_m"] == round(r_pin, 2)

    # Persists across manager restart
    cal_reloaded = SiteCalibrationManager(cfg, cal_path=cal_path, auto_boot_sweep=False)
    assert cal_reloaded.data.landmark_pin is not None
    assert abs(cal_reloaded.data.ground_slope_mrad - 4.0) < 0.6

    # HTML includes Pin Range controls and overlay click handler
    html = client.get("/", headers=hdrs).get_data(as_text=True)
    assert "btnPinRange" in html
    assert "handleVerifyOverlayClick" in html
    assert "pin_landmark" in html

    # Clear pin via API
    r_clr = client.post("/api/site_calibration", json={"action": "clear_landmark"}, headers=hdrs)
    assert r_clr.status_code == 200
    assert r_clr.get_json()["calibration"]["landmark_pin"] is None
