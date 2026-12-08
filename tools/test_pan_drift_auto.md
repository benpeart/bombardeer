# Automated Camera-Verified Pan Drift Test Guide (`test_pan_drift_auto.py`)

This guide explains how to run `test_pan_drift_auto.py` on the Raspberry Pi 5 to automatically verify that the Bombardeer pan and tilt axes return to exact mechanical home after high-speed ballistic slews (`P` commands)—with no tape marks or manual inspection required.

## 1. How It Works

Because the ESP32 stepper controller is open-loop, it always reports returning to `(0, 0)` even if the motor skipped steps or the belt slipped. `test_pan_drift_auto.py` closes the loop visually:

1. Captures a baseline grayscale image at `(0, 0)` using `Picamera2` (averaging 3 frames to reduce night IR sensor noise).
2. Crops the matching region to the left/center background (`x: 5%–75%`, `y: 8%–72%`), excluding the turret-mounted barrel on the right and porch rail at the bottom.
3. Executes bidirectional round-trip slews (`P(-pan, tilt)` $\rightarrow$ `P(0, 0)` and `P(+pan, tilt)` $\rightarrow$ `P(0, 0)`).
4. Runs sub-pixel OpenCV template matching (`TM_CCOEFF_NORMED`) after each return to measure true physical drift in pixels (`dx`, `dy`) and milliradians (`pan_err_mrad`, `tilt_err_mrad`).
5. Scores each return **PASS** or **FAIL**, and automatically saves a visual difference image (`pan_drift_fail_c<N>_<DIR>.jpg`) on any failure.

---

## 2. Prerequisites

1. **Clear the turret's swing arc:** Ensure the barrel and cables can move freely across the full test range (default `±750 mrad`, or `±43°`) without snagging.
2. **Ensure adequate scene contrast:** The test works in both daylight and IR night mode, as long as the camera sees fixed background features (trees, walkway, fence, or distant lights). If testing at night, make sure the IR floodlight is on.
3. **Verify Python dependencies on the Pi:**
   ```bash
   python3 -c "import serial, cv2, numpy; from picamera2 import Picamera2; print('OK')"
   ```
   *(These are already installed in the standard Bombardeer Pi environment.)*

---

## 3. Running the Test

`bombardeer.service` holds both the camera and the ESP32 serial port while running, so you must stop it before starting the script.

```bash
sudo systemctl stop bombardeer
python3 test_pan_drift_auto.py --zero --pan 750 --tilt -200 --cycles 3
sudo systemctl start bombardeer
```

Press **`Ctrl+C`** at any time to abort the test cleanly.

### Command-Line Options

| Flag | Default | Description |
| :--- | :--- | :--- |
| `--port` | Auto-detect | ESP32 serial port path (e.g., `/dev/ttyUSB0`). |
| `--baud` | `921600` | Serial baud rate (must match `main.cpp`). |
| `--pan` | `750` | Bidirectional pan slew amplitude in `mrad` (`750 mrad` $\approx 43^\circ$). |
| `--tilt` | `-200` | Tilt target in `mrad` during outer stops (tests simultaneous pan + tilt load). |
| `--cycles` | `3` | Number of full `RIGHT -> HOME` and `LEFT -> HOME` round-trip cycles. |
| `--max-drift-px` | `3.0` | Maximum allowed return-to-home drift in pixels (`3.0 px` $\approx 5.5\text{ mrad}$). |
| `--zero` | Off | Sends `H` to zero the ESP32's home coordinates before capturing the baseline. |

---

## 4. Validating the Results

### Expected Console Output

A healthy run with the tuned `main.cpp` settings (`PAN_STEPPER_MAXSPEEDHZ = 3400`, `PAN_STEPPER_ACCELERATION = 6000`) looks like this:

```text
Baseline captured (1280x720). Running 3 cycles (±750 mrad)...

Cycle 1 RIGHT | out 1.24s ( 988 mrad/s) back 1.23s ( 992 mrad/s) | drift: pan= +0.4px ( +0.7 mrad), tilt= -0.2px ( -0.4 mrad) | corr=0.97 [PASS]
Cycle 1 LEFT  | out 1.24s ( 990 mrad/s) back 1.24s ( 986 mrad/s) | drift: pan= -0.3px ( -0.6 mrad), tilt= +0.1px ( +0.2 mrad) | corr=0.97 [PASS]
...
OVERALL RESULT: PASS — zero measurable drift
```

### Pass Criteria

1. **Pixel & Angular Drift:** Both `pan` and `tilt` drift stay within `±3.0 px` (`±5.5 mrad`) on every cycle.
2. **Template Correlation (`corr`):** Remains `>= 0.65` (typically `0.90 – 0.99` in steady lighting).
3. **Slew Performance:** `750 mrad` moves complete in `1.1 – 1.4 s` with peak pan speed near `900 – 1,004 mrad/s`.
4. **Exit Code:** Returns `0` on full pass, `1` if any cycle fails (suitable for automated shell scripts).

### Inspecting Failure Diff Images

If any cycle prints `[FAIL]`, the script writes `pan_drift_fail_c<cycle>_<RIGHT|LEFT>.jpg` in the current directory:

* **Crisp doubled edges** (tree trunks, fence lines, or walkway edges appearing side-by-side) confirm **real physical drift** (stepper step-loss or mechanical slip).
* **Uniform brightness change** with no edge doubling indicates a **lighting shift** (e.g., passing clouds or a car's headlights) rather than mechanical drift—re-run the test.

---

## 5. Troubleshooting & Fixes

### A. Camera or Serial Port Busy

* **Error:** `No 'S' telemetry from ESP32` or `Picamera2` fails to acquire the camera.
* **Fix:** Confirm the service is stopped (`sudo systemctl stop bombardeer`) and no other process is holding `/dev/ttyUSB0` or the camera.

### B. Low Scene Contrast or Low Correlation (`corr < 0.65`)

* **Symptom:** `WARNING: Very low scene contrast` or `[FAIL]` with `corr < 0.65` even though the turret returned accurately.
* **Fix:** Turn on the IR illuminator at night, or run the test during steady daylight. Avoid running during rapidly shifting cloud shadows or heavy wind blowing foreground branches across the frame.

### C. Confirmed Physical Drift (`|pan| > 3.0 px` with Doubled Edges in Diff Image)

1. **Mechanical Slip (Pulley / Belt):** Power off the turret and check for play between the pan motor shaft, pulley, and ring gear. Tighten both pulley grub screws (seat one on the D-shaft flat) and verify timing belt tension.
2. **Cold-Weather Drag / Cable Snag:** Rotate the pan axis by hand across `±750 mrad` to check for stiff spots or taut cables near the outer stops.
3. **Stepper Torque Overload:** Verify `main.cpp` is flashed with `PAN_RUN_MA = 1400`, `PAN_STEPPER_ACCELERATION = 6000`, `PAN_STEPPER_MAXSPEEDHZ = 3400`, and `driver.TPWMTHRS(1200)`. If slip still occurs in freezing weather, reduce `PAN_STEPPER_ACCELERATION` to `4500` or set `PAN_FORCE_SPREADCYCLE = true`.
4. **24V Power Supply Sag:** Measure `VM` at the TMC2209 during simultaneous `P(-750, -200)` slews and confirm it stays above `23.5 V`.