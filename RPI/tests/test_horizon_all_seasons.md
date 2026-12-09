# Horizon Detection All-Seasons Regression Test (`test_horizon_all_seasons.py`)

This guide explains how to run `test_horizon_all_seasons.py`, add real-world yard/landscape photos as regression fixtures, and extend the synthetic seasonal test cases.

---

## Quick Answers: Resolution & Naming Convention

* **Resolution:** **Any resolution** readable by OpenCV (`cv2.imread`, e.g., `.png`, `.jpg`, `.jpeg`, `.webp`) is accepted. `estimate_daylight_horizon_and_roll()` automatically scales its detected row into canonical **1280×720** coordinates.
  * **Important:** The ground-truth `_y<NNN>` number in the filename **must be in canonical 720p pixel coordinates** (`0` = top edge, `720` = bottom edge).
  * If you measure the treeline/ground edge on an image whose height is not `720` px, convert it before naming the file:
    $$y_{720} = \text{round}\left(y_{\text{measured}} \times \frac{720}{\text{image\_height}}\right)$$
  * For best realism, use clean **16:9** daylight frames captured at level tilt (`tilt_mrad = 0.0`) with **Verify Grid OFF** and no HUD/browser chrome cropped into the image.
* **Naming Convention:** Filenames **must** contain `_y<digits>` (matched by regex `_y(\d+)`) indicating the true ground-to-treeline row in 720p space. Files without `_y<digits>` are silently skipped.
  * Examples:
    * `winter_overcast_y368.png`
    * `summer_noon_shadows_y375.jpg`
    * `snow_morning_y362.jpg`

---

## Directory Layout

Place real-world test images in `RPI/tests/fixtures/horizon/` next to the test file:

```text
RPI/
└── tests/
    ├── test_horizon_all_seasons.py
    ├── test_horizon_all_seasons.md
    └── fixtures/
        └── horizon/
            ├── winter_overcast_y368.png
            ├── summer_noon_y372.jpg
            └── snow_yard_y365.jpg
```

If `fixtures/horizon/` does not exist (or is empty), `test_optional_real_world_horizon_fixtures` passes cleanly without failing.

---

## Running the Tests

From the `RPI/` directory:

```bash
# Run only the all-season & fixture horizon tests
python -m pytest tests/test_horizon_all_seasons.py -v

# Run the full Bombardeer test suite
python -m pytest
```

---

## How Real-World Fixtures Are Evaluated

For every matching image in `RPI/tests/fixtures/horizon/`:

1. The test loads the image with `cv2.imread()` and runs `estimate_daylight_horizon_and_roll(img, cfg.camera, cfg.optics, tilt_mrad=0.0)`.
2. It asserts:
   * A horizon is returned (`y_est is not None`).
   * Confidence meets the boot-sweep acceptance threshold (`conf >= 0.38`).
   * The detected 720p row is within **`±32.0 px`** of the `_y<NNN>` label in the filename.

### How to Measure `y_720` on a New Photo

1. Open the clean camera snapshot (e.g., from a daytime audit snapshot or a clean 1280×720 capture) in any image viewer or editor that shows cursor `(x, y)` coordinates (Paint, GIMP, VS Code, Preview, etc.).
2. Hover along the **far walkable ground edge** (where the lawn/field meets the base of the trees, woods, or hillside—*not* the tops of the branches) across the center/left-center of the frame.
3. Note the vertical `y` pixel coordinate. If the image is `1280×720`, use that number directly; otherwise scale it by `720 / height`.
4. Save the image into `RPI/tests/fixtures/horizon/` with `_y<value>` in the filename and re-run `pytest`.

> **Tip:** Avoid including browser UI bars or `Verify Grid` overlay lines in fixture images—colored dashed lines and text can distort gradient and Lab color statistics.

---

## Extending the Synthetic Seasonal Cases

`test_horizon_detection_across_seasons_and_weather` uses `@pytest.mark.parametrize` with `_make_landscape(...)` to cover 6 baseline conditions:

1. `winter_overcast_noir` — Dark woods with similar NoIR Lab chroma to pink lawn, bare upper branches, and a mid-yard shadowed ditch.
2. `noon_sun_shadows_noir` — Harsh midday tree shadows cast across the lawn.
3. `summer_noir_pink_foliage` — Lush summer canopy and grass both reflecting near-IR as magenta/pink.
4. `winter_snow_overcast` — Bright snow-covered yard under overcast white sky with dark winter woods between them.
5. `autumn_leaves_rgb` — Mottled brown/orange autumn yard and foliage.
6. `open_field_ridge` — Minimal treeline where sky meets a distant field/ridge.

To add a new synthetic scenario, append a tuple to the `@pytest.mark.parametrize` list in `test_horizon_all_seasons.py`:

```python
("spring_foggy_morning", dict(
    y_edge=360,
    sky_bgr=(200, 205, 205),
    woods_bgr=(110, 118, 115),
    ground_bgr=(120, 138, 122),
    woods_top=250,
    woods_tex_amp=14.0,
)),
```

Synthetic cases assert `conf >= 0.40` and `abs(y_est - y_edge) <= 28.0` px.