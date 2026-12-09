"""All-season and weather regression tests for daylight horizon / far-ground-edge detection."""

import glob
import os
import re

import cv2
import numpy as np
import pytest

from bombardeer_pkg.config import load_config
from bombardeer_pkg.control.site_calibration import estimate_daylight_horizon_and_roll


def _make_landscape(
    y_edge: int,
    sky_bgr,
    woods_bgr,
    ground_bgr,
    woods_top: int = 240,
    woods_tex_amp: float = 28.0,
    ground_tex_amp: float = 6.0,
    add_noon_shadows: bool = False,
    add_dark_ditch: bool = False,
    add_bare_branches: bool = False,
    seed: int = 42,
) -> np.ndarray:
    """Synthesizes a 1280x720 outdoor scene with realistic perspective ground & vertical treeline texture."""
    rng = np.random.default_rng(seed)
    h, w = 720, 1280
    img = np.zeros((h, w, 3), dtype=np.float32)

    # 1. Sky
    img[:woods_top, :] = sky_bgr

    # 2. Bare winter branches / upper canopy against sky
    if add_bare_branches:
        for _ in range(18):
            bx = int(rng.integers(40, w - 40))
            cv2.line(img, (bx, y_edge), (bx + int(rng.integers(-60, 60)), int(rng.integers(20, 140))), (65, 62, 68), 4)
            for _ in range(4):
                tx = bx + int(rng.integers(-90, 90))
                ty = int(rng.integers(40, woods_top))
                cv2.line(img, (bx, int(rng.integers(100, woods_top))), (tx, ty), (75, 70, 78), 2)

    # 3. Treeline / wooded hillside band (vertical trunks + medium-scale clumped foliage texture)
    img[woods_top:y_edge, :] = woods_bgr
    clumps = rng.normal(0.0, woods_tex_amp, size=(h // 8, w // 4)).astype(np.float32)
    clumps = cv2.resize(clumps, (w, h), interpolation=cv2.INTER_LINEAR)[:, :, None]
    img[woods_top:y_edge, :] += clumps[woods_top:y_edge, :]
    for tx in range(30, w - 30, 38):
        jx = tx + int(rng.integers(-10, 10))
        cv2.line(
            img,
            (jx, max(40, woods_top - 40)),
            (jx, y_edge),
            (woods_bgr[0] * 0.65, woods_bgr[1] * 0.65, woods_bgr[2] * 0.65),
            6,
        )

    # 4. Walkable ground (foreshortened horizontal micro-texture)
    img[y_edge:, :] = ground_bgr
    gnd_noise = rng.normal(0.0, ground_tex_amp, size=(h // 4, w // 16)).astype(np.float32)
    gnd_noise = cv2.resize(gnd_noise, (w, h), interpolation=cv2.INTER_LINEAR)[:, :, None]
    img[y_edge:, :] += gnd_noise[y_edge:, :]

    # Optional mid-yard dark shadowed strip / ditch
    if add_dark_ditch:
        d0, d1 = min(h - 40, y_edge + 50), min(h - 20, y_edge + 72)
        img[d0:d1, :] *= 0.72

    # Optional harsh noon-sun tree shadows cast across the yard
    if add_noon_shadows:
        for sx in (180, 480, 820):
            cv2.ellipse(
                img,
                (sx, y_edge + 140),
                (140, 28),
                0,
                0,
                360,
                (ground_bgr[0] * 0.45, ground_bgr[1] * 0.45, ground_bgr[2] * 0.45),
                -1,
            )

    # Right-side barrel silhouette (matches live camera framing)
    cv2.line(img, (880, 260), (1280, 140), (55, 50, 58), 46)
    return np.clip(img, 0, 255).astype(np.uint8)


@pytest.mark.parametrize(
    "season,kwargs",
    [
        # 1. Overcast winter NoIR (same Lab chroma on dark woods & pink lawn + bare branches + ditch)
        ("winter_overcast_noir", dict(
            y_edge=368, sky_bgr=(215, 220, 218), woods_bgr=(82, 74, 88), ground_bgr=(134, 122, 142),
            woods_top=285, woods_tex_amp=16.0, add_dark_ditch=True, add_bare_branches=True,
        )),
        # 2. Harsh noon sun with dark tree shadows across pink NoIR lawn
        ("noon_sun_shadows_noir", dict(
            y_edge=365, sky_bgr=(230, 210, 175), woods_bgr=(95, 82, 105), ground_bgr=(162, 142, 175),
            woods_top=240, woods_tex_amp=26.0, add_noon_shadows=True,
        )),
        # 3. Summer lush foliage on NoIR camera (bright magenta canopy + magenta lawn)
        ("summer_noir_pink_foliage", dict(
            y_edge=380, sky_bgr=(220, 200, 170), woods_bgr=(130, 118, 145), ground_bgr=(148, 134, 160),
            woods_top=210, woods_tex_amp=30.0,
        )),
        # 4. Heavy snow on yard + overcast white sky + dark winter woods in between
        ("winter_snow_overcast", dict(
            y_edge=370, sky_bgr=(212, 214, 216), woods_bgr=(72, 74, 78), ground_bgr=(215, 218, 222),
            woods_top=260, woods_tex_amp=22.0, add_bare_branches=True,
        )),
        # 5. Autumn leaves & mottled brown/orange yard + wooded treeline
        ("autumn_leaves_rgb", dict(
            y_edge=355, sky_bgr=(215, 195, 160), woods_bgr=(55, 85, 125), ground_bgr=(70, 115, 130),
            woods_top=230, woods_tex_amp=28.0, ground_tex_amp=11.0,
        )),
        # 6. Open field / distant ridge (sky directly meets field, minimal treeline)
        ("open_field_ridge", dict(
            y_edge=340, sky_bgr=(225, 205, 175), woods_bgr=(140, 155, 150), ground_bgr=(90, 135, 95),
            woods_top=325, woods_tex_amp=10.0,
        )),
    ],
)
def test_horizon_detection_across_seasons_and_weather(season, kwargs):
    cfg = load_config(env={"BOMBARDEER_PASS": "testpass123"})
    frame = _make_landscape(**kwargs)
    y_est, yt_mrad, _, conf = estimate_daylight_horizon_and_roll(frame, cfg.camera, cfg.optics, tilt_mrad=0.0)
    assert y_est is not None, f"{season}: returned None"
    assert conf >= 0.40, f"{season}: low confidence {conf:.2f}"
    err_px = abs(y_est - kwargs["y_edge"])
    assert err_px <= 28.0, f"{season}: y_est={y_est:.1f} vs true y={kwargs['y_edge']} (err={err_px:.1f} px, {yt_mrad:+.1f} mrad)"


def test_optional_real_world_horizon_fixtures():
    """
    Drop any real yard/landscape images into RPI/tests/fixtures/horizon/ named
    like `<label>_y<true_720_y>.jpg` (e.g. `winter_dec_y368.png`) to calibrate
    and regression-test against real camera frames.
    """
    fixture_dir = os.path.join(os.path.dirname(__file__), "fixtures", "horizon")
    if not os.path.isdir(fixture_dir):
        return
    cfg = load_config(env={"BOMBARDEER_PASS": "testpass123"})
    for path in sorted(glob.glob(os.path.join(fixture_dir, "*.*"))):
        m = re.search(r"_y(\d+)", os.path.basename(path))
        if not m:
            continue
        true_y = float(m.group(1))
        img = cv2.imread(path)
        assert img is not None, f"Failed to read {path}"
        y_est, _, _, conf = estimate_daylight_horizon_and_roll(img, cfg.camera, cfg.optics, tilt_mrad=0.0)
        assert y_est is not None and conf >= 0.38
        assert abs(y_est - true_y) <= 32.0, f"{os.path.basename(path)}: y_est={y_est:.1f} vs true={true_y:.1f}"
