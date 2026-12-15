"""Regression tests for shallow-angle and cross-slope ground-plane HEIGHT veto."""

from dataclasses import replace

from bombardeer_pkg.config import load_config
from bombardeer_pkg.control.ballistics import evaluate_ground_plane


def _calibrated_site_optics():
    cfg = load_config(env={})
    optics = replace(
        cfg.optics,
        camera_mount_height_m=1.366,
        ground_slope_mrad=14.76,
        horizon_y_offset_720=0.0,
    )
    return cfg.camera, optics, cfg.wildlife.max_animal_height_m


def test_night_deer_straight_ahead_not_falsely_height_rejected():
    """
    Reproduces VETO_20261215_033127_999.jpg: real deer ~22 yd straight ahead
    at Turret=(0, 0) with night IR leg occlusion (by2=383, bh=26 px, net_dep~28 mrad).
    Must be accepted instead of falsely rejected as REJ:HEIGHT(2.28m).
    """
    cam, optics, max_h = _calibrated_site_optics()
    ok, reason, fused_r = evaluate_ground_plane(
        box_xyxy=[380, 357, 421, 383],
        tilt_at_cap=0.0,
        stadia_range_m=19.75,
        max_animal_height_m=max_h,
        cam=cam,
        optics=optics,
        roll_mrad=0.0,
        yard_top_mrad=29.6,
        use_ground_range=True,
        pan_at_cap=0.0,
    )
    assert ok, f"Real deer at 22yd should not be rejected (got {reason})"
    assert reason is None
    assert 15.0 <= fused_r <= 28.0


def test_night_deer_panned_left_cross_slope_not_falsely_height_rejected():
    """
    Reproduces VETO_20261215_032739_501.jpg: real deer ~50 ft panned left
    at Turret=(+843, -171) with cross-slope + IR leg occlusion (by2=293, bh=27 px).
    Must be accepted and keep fused range close to stadia rather than blowing up.
    """
    cam, optics, max_h = _calibrated_site_optics()
    ok, reason, fused_r = evaluate_ground_plane(
        box_xyxy=[776, 266, 811, 293],
        tilt_at_cap=-171.0,
        stadia_range_m=19.01,
        max_animal_height_m=max_h,
        cam=cam,
        optics=optics,
        roll_mrad=0.0,
        yard_top_mrad=29.6,
        use_ground_range=True,
        pan_at_cap=843.0,
    )
    assert ok, f"Real deer panned left at 50ft should not be rejected (got {reason})"
    assert reason is None
    assert 14.0 <= fused_r <= 24.0


def test_tall_false_positive_still_rejected_by_height_veto():
    """Tall non-deer objects (e.g. 2.5m bush/tree/person at 10m) must still be rejected."""
    cam, optics, max_h = _calibrated_site_optics()
    # At 10m from H=1.366m, slope=+14.76mrad -> net_dep~137 mrad -> opt_dep~152 mrad -> by2~443 px
    # A 2.5m tall object at 10m subtends ~135 px -> box y=[308, 443]
    ok, reason, _ = evaluate_ground_plane(
        box_xyxy=[600, 308, 670, 443],
        tilt_at_cap=0.0,
        stadia_range_m=10.0,
        max_animal_height_m=max_h,
        cam=cam,
        optics=optics,
        roll_mrad=0.0,
        yard_top_mrad=29.6,
        use_ground_range=True,
        pan_at_cap=0.0,
    )
    assert not ok
    assert reason is not None and reason.startswith("HEIGHT(")
