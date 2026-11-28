"""Regression tests for noon-sun NoIR boot-sweep horizon estimation under harsh tree shadows."""

import numpy as np

from bombardeer_pkg.config import load_config
from bombardeer_pkg.control.site_calibration import estimate_daylight_horizon_and_roll


def test_daylight_horizon_ignores_sunlit_noir_pink_grass_and_hard_shadows():
    """
    In direct noon sun on an IMX708 NoIR sensor, sunlit grass reflects bright warm
    pink/magenta (R > B, luma ~165-175) interleaved with deep black tree shadows
    (luma ~65). estimate_daylight_horizon_and_roll() must still lock cleanly onto
    the true far ground edge without classifying sunlit lawn as sky.
    """
    cfg = load_config(env={})
    rng = np.random.default_rng(7)
    frame = np.zeros((720, 1280, 3), dtype=np.uint8)

    # Cool blue/cyan sky (BGR: B > R)
    frame[:200, :] = (180, 155, 110)
    # Bare winter branches / treeline down to y=380 (+37 mrad)
    frame[200:380, :] = rng.integers(55, 125, size=(180, 1280, 3), dtype=np.uint8)
    # Bright warm sunlit NoIR pink lawn (B=155, G=150, R=175)
    frame[380:, :] = (155, 150, 175)
    # Harsh horizontal tree shadows across the foreground lawn
    frame[415:460, :] = (65, 62, 74)
    frame[500:530, :] = (65, 62, 74)

    y_720, yt_mrad, _, conf = estimate_daylight_horizon_and_roll(frame, cfg.camera, cfg.optics, tilt_mrad=0.0)
    assert y_720 is not None and yt_mrad is not None
    assert abs(y_720 - 380.0) <= 16.0
    assert 10.0 <= yt_mrad <= 65.0
    assert conf >= 0.70


def test_daylight_horizon_handles_overcast_and_rejects_night():
    cfg = load_config(env={})
    rng = np.random.default_rng(11)

    overcast = np.zeros((720, 1280, 3), dtype=np.uint8)
    overcast[:220, :] = (210, 195, 170)
    overcast[220:390, :] = rng.integers(35, 95, size=(170, 1280, 3), dtype=np.uint8)
    overcast[390:, :] = (75, 125, 80)

    y_720, yt_mrad, _, conf = estimate_daylight_horizon_and_roll(overcast, cfg.camera, cfg.optics, tilt_mrad=0.0)
    assert y_720 is not None and abs(y_720 - 390.0) <= 15.0
    assert conf >= 0.70

    night = np.full((720, 1280, 3), 18, dtype=np.uint8)
    yn, mn, _, cn = estimate_daylight_horizon_and_roll(night, cfg.camera, cfg.optics, tilt_mrad=0.0)
    assert yn is None and mn is None and cn == 0.0
