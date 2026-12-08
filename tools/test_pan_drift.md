# Pan Drift & Repeatability Test Guide (`test_pan_drift.py`)

This guide explains how to run `test_pan_drift.py` to verify that the Bombardeer pan axis completes high-speed ballistic slews (`P` commands) without skipping stepper poles or slipping mechanically on the pulley/belt.

Because the ESP32 stepper controller is **open-loop**, it will always report returning to `(0, 0)` even if steps were lost. Validating true zero drift requires comparing the **physical turret alignment** before and after the test.

---

## 1. Prerequisites & Physical Setup

1. **Clear the turret's swing arc:** Ensure the barrel and cables can swing freely across the full test amplitude (default `±750 mrad`, or `±43°`) without snagging on the porch rail or harness.
2. **Create a physical reference mark:**
   * **Option A (Tape Mark):** Place a piece of masking tape across the rotating turret ring and stationary base at `(0, 0)`, draw a crisp vertical line across both pieces, and slice the tape at the seam.
   * **Option B (Visual Landmark):** Note the exact position of a fixed distant landmark (such as a tree trunk, fence post, or distant light) relative to the barrel or camera center.
3. **Verify `pyserial` is installed:**
   ```bash
   python3 -c "import serial; print(serial.__version__)"
   ```
   If missing, install it with `pip install pyserial` (or `sudo apt install python3-serial`).

---

## 2. Running the Test

### On the Raspberry Pi

Stop the `bombardeer` service first so it releases the ESP32 serial port:

```bash
sudo systemctl stop bombardeer
python3 test_pan_drift.py --zero --pan 750 --tilt -200 --cycles 3 --dwell 2.0
```

When finished, restart the service:

```bash
sudo systemctl start bombardeer
```

### On Windows (Direct USB to ESP32)

Pass the COM port explicitly:

```powershell
python test_pan_drift.py --port COM5 --zero --pan 750 --tilt -200 --cycles 3 --dwell 2.0
```

### Command-Line Options

| Flag | Default | Description |
| :--- | :---: | :--- |
| `--port` | Auto-detect | Serial port path (e.g., `/dev/ttyUSB0` or `COM5`). |
| `--baud` | `921600` | Serial baud rate (must match `Serial.begin(921600)` in `main.cpp`). |
| `--pan` | `750` | Bidirectional pan slew amplitude in `mrad` (`750 mrad ≈ 43°`). |
| `--tilt` | `0` | Tilt target in `mrad` during outer stops (use `-200` to test simultaneous pan+tilt slews). |
| `--cycles` | `3` | Number of full `(-pan) -> 0 -> (+pan) -> 0` round-trip cycles. |
| `--dwell` | `1.5` | Seconds to pause at `(0, 0)` so you can inspect alignment. |
| `--zero` | Off | Sends `H` to zero the ESP32's home coordinates before starting. |

Press **`Ctrl+C`** at any time to immediately send an emergency halt (`X`) to the ESP32.

---

## 3. Validating the Results

### Expected Console Output

With the tuned `main.cpp` settings (`PAN_STEPPER_MAXSPEEDHZ = 3400`, `PAN_STEPPER_ACCELERATION = 6000`), a healthy run looks like this:

```text
Connecting to /dev/ttyUSB0 @ 921600 baud...
Connected | Initial pose: Pan=+0 mrad, Tilt=+0 mrad
Zeroed home coordinates via 'H'.

--- Cycle 1/3 ---
  P( -750, -200) -> arrived ( -750, -200) in 1.24s | peak pan    985 mrad/s
  P(   +0,   +0) -> arrived (   +0,   +0) in 1.23s | peak pan    992 mrad/s
  P( +750, -200) -> arrived ( +750, -200) in 1.24s | peak pan    988 mrad/s
  P(   +0,   +0) -> arrived (   +0,   +0) in 1.24s | peak pan    990 mrad/s
```

### Pass Criteria

1. **Telemetry Arrival:** Every waypoint arrives within `±3 mrad` of the commanded target without timing out.
2. **Slew Timing & Peak Speed:** A `750 mrad` slew completes in **`1.1 – 1.4 s`** with a reported peak pan speed near **`900 – 1,004 mrad/s`**.
3. **Physical Alignment (Critical Check):** At the end of all 3 cycles, the tape marks on the turret ring and base line up identically (or your visual landmark returns within `±3 px` on the live feed).
4. **Acoustics:** Smooth ramp-up and ramp-down with no sharp clunking, buzzing stalls, or belt ratcheting.

---

## 4. Troubleshooting & Fixes

### A. Script Fails to Connect or Receives No Telemetry

* **Error:** `No ESP32 serial port found` or `No 'S' telemetry received from ESP32.`
* **Causes & Fixes:**
  1. **Port still held by Bombardeer:** Run `sudo systemctl stop bombardeer` and confirm nothing else holds the port (`lsof /dev/ttyUSB0`).
  2. **Wrong port or permissions:** Pass `--port /dev/ttyUSB0` (or `/dev/ttyACM0`) explicitly, and verify your user is in the `dialout` group (`groups $USER`).
  3. **ESP32 brownout or unpowered:** Check that the ESP32 power LED is lit and USB cable is data-capable.

### B. Move Times Out (`TimeoutError: Timed out waiting for P(...)`)

* **Causes & Fixes:**
  1. **Xbox controller override active:** If a paired Xbox controller is connected and its stick is drifting past `DEADZONE_RADIUS`, `main.cpp` ignores serial commands. Power off the controller and retry.
  2. **Firmware travel boundary clamp:** Check that `--pan` is within `±3141 mrad` (`±180°`) and `--tilt` is within `±392 mrad` (`±22.5°`).

### C. Turret Drifts Physically (Tape Marks Do Not Line Up After Return)

Work through these checks in order:

#### 1. Mechanical Slip (Pulley or Belt)
* **Symptom:** Drift is inconsistent or happens even at low speeds (`--pan 400`), or you hear a sharp click/ratchet during direction reversals.
* **Fix:**
  * Power off the turret, hold the turret head firmly, and try turning the motor pulley by hand.
  * Tighten both grub screws on the pan motor pulley (ensure one is seated flat against the D-shaft; add blue Loctite if it backs out).
  * Inspect the 246:37 timing belt for slack or worn teeth and re-tension if it can jump teeth under sudden load.

#### 2. Cold-Weather Drag or Cable Snag
* **Symptom:** Drift occurs only in one direction (e.g., always loses travel going negative/right) or only on freezing mornings.
* **Fix:**
  * With power off, rotate the pan axis slowly by hand across the full `±750 mrad` arc and feel for tight spots, stiff grease, or pulling camera/power cables.
  * Add slack to the harness loop so it never goes taut near the outer pan stops.

#### 3. Stepper Torque Overload or Late Chopper Transition
* **Symptom:** Turret tracks cleanly at slow speeds, but loses steps mid-ramp during fast `P()` slews with a brief buzz/stutter.
* **Fix (in `main.cpp`):**
  * Confirm you flashed the updated pan settings:
    * `PAN_RUN_MA = 1400`
    * `PAN_STEPPER_ACCELERATION = 6000`
    * `PAN_STEPPER_MAXSPEEDHZ = 3400`
    * `driver.TPWMTHRS(1200)`
  * If step loss persists in freezing temperatures, lower `PAN_STEPPER_ACCELERATION` further (e.g., `4500`) or set `PAN_FORCE_SPREADCYCLE = true` to run full-time SpreadCycle for maximum dynamic torque.

#### 4. Power Supply Voltage Sag
* **Symptom:** Pan skips steps most noticeably when **both** pan and tilt slew simultaneously (`--tilt -200`), or the TMC2209 resets mid-test.
* **Fix:**
  * Measure voltage at the TMC2209 `VM` terminals during a simultaneous `P(-750, -200)` move.
  * Ensure a stiff **24V** supply (6A minimum, 10A recommended) that stays above **23.5V** under load. Running on 12V or an undersized brick severely limits high-speed NEMA 17 torque.