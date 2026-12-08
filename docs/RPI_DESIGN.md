# Raspberry Pi 5 Software Architecture & Control Design

This document specifies the internal architecture of the Raspberry Pi 5 runtime (`bombardeer.py` and `bombardeer_pkg/`), covering process/thread isolation, concurrency locks, sensor timestamp alignment, deer-kinematics Kalman filtering, zero-config site self-calibration, parallax and drag ballistics, the 50 Hz latency-aware motion controller, and the web console API.

For the neural perception pipeline (PiSP `12 MP`/`3 MP` switching, strict single-in-flight Hailo IPC, horizon-anchored tile packing, and MegaDetector v6 safety vetoes), see [`WILDLIFE_PERCEPTION.md`](WILDLIFE_PERCEPTION.md). For the wire contract with the ESP32, see [`SERIAL_PROTOCOL.md`](SERIAL_PROTOCOL.md).

---

## 1. Package Structure (`bombardeer_pkg/`)

```text
bombardeer/
├── bombardeer.py                      # Gunicorn WSGI entrypoint & standalone CLI runner
├── config.yaml                        # Runtime defaults (camera, optics, ballistics, control, wildlife, storage)
├── pytest.ini                         # Pytest configuration (pythonpath = ., testpaths = tests)
├── site_calibration.json              # Persisted site calibration (far ground edge, roll, height, slope)
└── bombardeer_pkg/
    ├── config.py                      # Dataclass schema & YAML/environment loader
    ├── state.py                       # SystemState (4 lock planes, WILDLIFE default) & TurretCommandBus
    ├── utils.py                       # Linux sched_setaffinity, sd_notify, audit snapshot writer
    ├── control/
    │   ├── ballistics.py              # TargetKinematics, parallax, roll-aware horizon, inverse-variance fusion & drag ToF
    │   ├── daylight_gate.py           # Solar-elevation daylight live-fire lockout (Night Arm: ON / 24H)
    │   ├── home_rezero.py             # Automatic pre-move visual home verification & ESP32 'H' re-zeroing
    │   ├── kalman.py                  # Encapsulated 4-state TargetKalmanFilter (anisotropic Q/R & velocity clamp)
    │   ├── site_calibration.py        # SiteCalibrationManager (manual boot sweep, walk-test Huber+Tukey, landmark pin, passive fit)
    │   └── motion_servo.py            # 50 Hz dual-mode servo, TrackingPolicy deadbands, daylight gate & re-zero/cal yield
    ├── hardware/
    │   ├── lores_ring.py              # Unified always-on pre-allocated LoresFrameRing (pre-roll, audit lookup, home ref)
    │   ├── recorder.py                # Async 1280x720 event MP4 recorder & disk quota manager
    │   ├── serial_link.py             # Non-reset 921.6k baud ESP32 UART worker (P/V/X/T/H)
    │   └── vision_pipeline.py         # VisionRuntime, VisionMain (Cores 0–2) & HudEncoder (Core 1)
    ├── perception/
    │   ├── base.py                    # BaseTargetDetector abstract base class
    │   ├── aruco.py                   # 1280x720 ArUco calibration detector (CPU)
    │   ├── tiling.py                  # Horizon-anchored multi-tile & TRK-1:1 crop planner
    │   ├── mdv6_decoder.py            # Vectorized YOLOv9 decoder, pre-NMS barrel mask & scene-wide veto
    │   ├── hailo_worker.py            # Spawned HailoNPUProcess worker loop
    │   └── hailo_detector.py          # HailoWildlifeDetector IPC, single-in-flight gating & supervisor
    └── web/
        ├── app.py                     # Flask Basic-Auth REST API (/api/mode, /api/health, /api/site_calibration, /video_feed)
        └── templates/
            └── index.html             # Compact single-screen HUD console, Walk Cal UI & Verify Grid SVG overlay
```

---

## 2. Multi-Core & Multi-Process Topology

Gunicorn runs with **`--workers 1 --threads 16`** so exactly one OS process owns the camera, serial port, and Hailo-8 device while 16 worker threads serve concurrent HTTP API requests and MJPEG viewers without blocking.

Inside that worker process, `VisionRuntime.start()` spawns the `HailoNPUProcess` subprocess **before** starting any Python threads (preventing multithreaded `spawn`/`fork` deadlocks) and pins threads across the Raspberry Pi 5's four Cortex-A76 cores via `os.sched_setaffinity`. Core 3 is kept strictly isolated for deterministic `50 Hz` motion control and serial I/O, while `VisionMain` spans Cores `0–2` so OpenCV's internal thread pool can parallelize `ARUCO` mode without starving `MotionServo`:

```text
+-----------------------------------------------------------------------------------+
|                        Gunicorn Worker Process (PID 1)                            |
|                                                                                   |
|  [Cores 0–2] VisionMain Thread (14.4–30 Hz)                                       |
|              • Picamera2 capture_request() + post-capture (pan_cap, tilt_cap)     |
|              • MappedArray minimal-ROI copy -> reusable roi_scratch               |
|              • Always-on LoresFrameRing (pre-roll, audit lookup & home re-zero)   |
|              • SiteCalibrationManager & VisualHomeRezeroManager orchestration     |
|              • 1 Hz fenced ISP Day/Dusk & HDR/Monochrome hysteresis evaluator     |
|              • World-space tentative confirmation, nearest-neighbor locking,      |
|                scene-wide VETO_ACTIVE safety abort & calibrated Kalman updates     |
|              • systemd WATCHDOG=1 heartbeat (every 2.0 s)                         |
|                                                                                   |
|  [Core 1]    HudEncoder Thread (up to 15 Hz, active only when web clients open)   |
|              • Projects locked target box into live (pan, tilt) pose              |
|              • Draws roll-compensated metric horizon & 6'0" far deer head line,   |
|                reticle, boxes, high-contrast status pill & calibration banners    |
|              • Encodes 1280x720 JPEG (quality=75) -> SystemState.set_latest_jpeg()|
|                                                                                   |
|  [Core 1]    VidRecorder Thread                                                   |
|              • Writes 1280x720 event clips (2.0 s pre-roll + 3.0 s post-roll)     |
|              • Enforces min_free_space_gb (5.0 GB) & max_recordings_storage_gb    |
|                                                                                   |
|  [Core 2]    HailoNPUProcess (Separate OS Process via multiprocessing.spawn)      |
|              • Owns Hailo-8 PCIe VDevice & MDV6-yolov9-c-1280.hef                 |
|              • Reads 12 MP / 3 MP ROI from POSIX SharedMemory via Pipe IPC        |
|                                                                                   |
|  [Core 3]    MotionServo Thread (Deterministic 50 Hz / 20 ms tick)                |
|              • Yields to SiteCalibrationManager & VisualHomeRezeroManager         |
|              • Forward-projects Kalman state to actuation timestamp               |
|              • Computes drag ballistics, parallax & TrackingPolicy P/V commands   |
|              • Enforces elevation ceiling, DaylightSafetyGate & fire interlocks   |
|                                                                                   |
|  [Core 3]    TurretSerial Thread (921,600 Baud UART)                              |
|              • Drains TurretCommandBus (HALT / TRIGGER priority over motion)      |
|              • Parses ESP32 'S' telemetry into 300-sample circular history buffer |
+-----------------------------------------------------------------------------------+
```

---

## 3. Segregated Lock Architecture (`SystemState`)

To eliminate priority inversion between 50 Hz motor control, 30 Hz camera capture, and HTTP streaming, shared state in `bombardeer_pkg/state.py` is partitioned across **four independent locks** plus owned sub-controllers (`command_bus`, `target_filter`, `site_calibration`, `home_rezero`, `daylight_gate`):

1. **`_mode_lock`:** Guards `turret_mode` (`OFF`, `ON`, `CALIBRATE`, `ARMED`), `calibrate_primed`, registered detectors, and `_active_detector_type` (defaults to **`"WILDLIFE"`** on startup to avoid CPU-bound ArUco overhead). Exposes `get_armed_substate()` (`"LIVE"` vs `"NIGHT_SCHEDULE"`) and detector-driven `get_tracking_policy(mode)`.
2. **`_telemetry_lock`:** Guards instantaneous turret state (`pan_mrad`, `tilt_mrad`, `is_moving`, `is_firing`) and the **300-sample** `_telemetry_history` deque (`3–6 s` at `50–100 Hz`, `15 s` at `20 Hz`) used for retroactive capture-time pose interpolation across `110–350 ms` NPU cycles.
3. **`_target_lock`:** Guards `_primary_target` (bounding box, center, fused range, `capture_mono`, `last_seen_mono`), health metrics (`serial_connected`, `sensor_mode`, `sensor_fps`, `npu_fps`, `npu_latency_ms`, `npu_scan_mode`, `recorder_active`, `free_disk_gb`), `get_npu_latency_sec()`, `site_calibration` / `home_rezero` / `daylight_gate` status snapshots, and active HUD alerts.
4. **`_frame_lock`:** Guards `_latest_jpeg` bytes and `_active_web_clients` so `/video_feed` streaming threads never contend with `MotionServo` or `VisionMain`.

---

## 4. DMA-Safe Camera Capture, Epoch Fencing & Timestamp Alignment

### 4.1 Post-Capture Pose Lookup & Reusable Scratch Buffer
In `VisionMain` (`bombardeer_pkg/hardware/vision_pipeline.py`), `capture_request()` can block up to `~69 ms` in `DAY_12MP`. To prevent pose lag on `prepare_plan()` and `TRK-1:1` crops:
1. `mono_now = time.monotonic()` is stamped immediately after `capture_request()` returns.
2. `_estimate_capture_mono()` computes the true mid-exposure instant using `time.CLOCK_BOOTTIME` and `metadata["SensorTimestamp"]`:
   $$t_{\text{capture}} = t_{\text{arrival}} - \left(t_{\text{boot\_now}} - \frac{\text{SensorTimestamp}}{10^9}\right) - 0.5 \cdot t_{\text{exposure}}$$
3. `(pan_cap, tilt_cap) = state.get_turret_pos_at_time(capture_mono)` is queried *before* projecting `active_track_box` and calling `wildlife_detector.prepare_plan(..., tilt_cap, active_track_box, pan_mrad=pan_cap)`.
4. Inside `MappedArray`, the minimal native ROI is copied via `np.copyto()` into a reusable `roi_scratch` NumPy buffer, `roi_view` and `m` are cleared, and `req_frame.release()` executes immediately in `finally`—preventing `BufferError: cannot close exported pointers exist`.
5. Every captured `frame_lores` is copied once into the unified always-on **`LoresFrameRing`** (`bombardeer_pkg/hardware/lores_ring.py`) with its lightweight pose metadata `(capture_mono, pan_cap, tilt_cap, hw_moving, is_monochrome)`. This single pre-allocated pool eliminates separate per-frame audit heap copies and serves event video pre-roll (`get_recent_frames`), timestamp-matched `ACQUIRE`/`VETO`/`VETO_ACTIVE` audit snapshots (`get_closest(..., max_delta_sec=0.08)` in both `WILDLIFE` and `ARUCO` modes), and pre-move home re-zero references (`get_last_stationary_home`).

### 4.2 Transition Fencing (`DAY_12MP <-> DUSK_3MP`, Detector Switches & Serial Reconnect)
Before reconfiguring Picamera2 or switching detectors, `VisionMain` ensures `wildlife_detector.is_idle()` and `not site_calibration.is_motion_owned()`, clears `roi_scratch` and `lores_ring`, calls `state.home_rezero.invalidate_reference("sensor_mode_switch")` and `wildlife_detector.discard_older_than(min_valid_capture_mono)`, and runs `gc.collect()` after `picam2.stop()`. Any late NPU batch with `eff_capture_mono < min_valid_capture_mono` is dropped cleanly.

---

## 5. Kinematics, Encapsulated Kalman Filter & Drag Ballistics

### 5.1 Camera-to-Bore Parallax, Inverse Projection & Deer Head Envelope (`ballistics.py`)
All detections map into canonical `1280×720` coordinates ($c_x = 640$, $c_y = 360$, $f = 540.4\text{ px}$, scale $= 1.850\text{ mrad/px}$). Because the camera sits `170 mm` left (`camera_offset_x_mm = -170.0`) and `60 mm` below (`camera_offset_y_mm = -60.0`) the bore centerline, `image_px_to_world_mrad()` applies range-dependent parallax convergence at fused distance $D$ (mm):

$$\Delta\theta_{\text{pan,parallax}} = \frac{-\text{OffsetX}}{D} \times 1000 \quad [\text{mrad}], \qquad \Delta\theta_{\text{tilt,parallax}} = \frac{\text{OffsetY}}{D} \times 1000 \quad [\text{mrad}]$$

* `project_world_to_image_px()` provides the exact inverse projection—used to center `TRK-1:1` crops, project `tentative_target` across `350 ms` scans, and keep the live HUD target box locked on the deer during turret slews.
* `compute_deer_head_ceiling_mrad()` computes the perspective-accurate elevation of a `6'0"` (`1.8288 m`) standing deer's head across both near (`min_valid_range_m`) and far (`far_ground_mrad`, fallback `max_engage_range_m`) yard edges via $\theta_{\text{head}}(Z) = s + \arctan((H_{\text{cam}} - H_{\text{deer}}) / Z)$, returning `(ceiling_mrad, far_head_mrad, near_head_mrad)`.

### 5.2 Western Virginia White-Tailed Deer Kinematics (`TargetKinematics`)
`compute_target_kinematics(range_m, optics)` (called with site-calibrated `metric_optics` from `SiteCalibrationManager`) derives physically grounded angular bounds from real white-tailed deer gaits (lateral sprint $v_{\max} = 12\text{ m/s}$ / `~27 mph`, radial charge/retreat $v_r = 6.0\text{ m/s}$, lateral acceleration $a_{\max} = 3.5\text{ m/s}^2$, vertical bounding allowance $v_z = 0.6\text{ m/s}$, $a_z = 0.5\text{ m/s}^2$, mature buck head-up height `1.85 m`), calibrated mount height $H$, range $R$, and lens `mrad_per_pixel`:

$$\omega_{\text{pan,max}}(R) = \min\!\left(850,\ \frac{1000 \cdot v_{\max}}{R}\right), \qquad \omega_{\text{tilt,max}}(R) = \min\!\left(180,\ \frac{1000 \cdot H \cdot v_r}{R^2 + H^2} + \frac{1000 \cdot v_z}{R}\right)$$

Measurement variances combine optical pixel jitter ($\sigma_{\text{pan,px}} = 3.0\text{ px} \cdot \text{mrad/px}$, $\sigma_{\text{tilt}} = 4.5\text{ px} \cdot \text{mrad/px}$) with a $1/R$ grazing head/body articulation term (`body_jitter_pan_m = 0.08 m` in pan, $R_{\text{meas}} = \sigma^2$), preventing close-range grazing head-bobbing and sway from exciting spurious pan/tilt velocity.

### 5.3 Encapsulated 4-State Kalman Filter with Damped Coasting (`kalman.py`)
`TargetKalmanFilter` tracks `[pan_mrad, tilt_mrad, v_pan_mrad_s, v_tilt_mrad_s]` in world coordinates with all state access and clamping atomic under `self._lock`:
* **Consistent Hold-Then-Decay Velocity Transition:** Both `update_measurement()` and `predict_state()` use the exact analytical hold-then-exponential-decay model ($v(t) = v_0$ for $\Delta t \le t_{\text{hold}}$, then $v(t) = v_0 e^{-\lambda (\Delta t - t_{\text{hold}})}$ and $\Delta x = v_0 (t_{\text{hold}} + (1 - e^{-\lambda u}) / \lambda)$). Pan holds through normal NPU latency (`pan_hold_sec = max(0.35, npu_lat + 0.08)`, $\lambda_{\text{pan}} = 3.5\text{ s}^{-1}$) while tilt decays rapidly (`0.12 s` hold, $\lambda_{\text{tilt}} = 6.5\text{ s}^{-1}$)—so dropouts smoothly decelerate to a bounded wait position instead of linearly coasting into mechanical limits or slingshotting on re-acquisition.
* **Anisotropic Damped `Q(dt)` & `R`:** `update_measurement(..., kinematics=kin)` applies separate pan/tilt acceleration process noise and measurement variances strictly using `capture_mono` (`dt` clamped to `[0.001, 1.8] s`, ignoring out-of-order frames), scaling `Q`'s velocity cross-covariance by the exponential velocity decay factor so post-dropout re-acquisitions update position without injecting a spurious velocity slingshot.
* **Capped-`dt` Physical-Step Innovation Gate:** Measurement jumps exceeding $\omega_{\max}(R)\cdot \min(dt, 0.65\text{ s}) + 3\sigma_\theta$ are clamped before `kf.correct()` and dampen post-update velocity (`0.25×` pan, `0` tilt), rejecting cross-yard deer swaps and outlier spikes.
* **Atomic Velocity & Position Clamping:** `statePost[2, 0]` and `statePost[3, 0]` are clamped to `±max_v_pan` and `±max_v_tilt` (`<= 180 mrad/s`) inside `update_measurement()`, while `clamp_position()` zeroes boundary velocity when software travel or elevation-ceiling limits are hit.
* **Non-Mutating Read-Only Queries:** `predict_state(query_mono, pan_hold_sec=...)` returns `(pan, tilt, decayed_v_pan, decayed_v_tilt)` up to `2.5 s` without mutating `statePost` or `errorCovPost`, and `get_last_state()` returns the un-extrapolated position and capture timestamp for dual-reference target association.

### 5.4 Anisotropic & Range-Consistent Target Locking (`vision_pipeline.py`)
* **Locked Target Association:** Inside `if is_new_batch:`, `VisionMain` evaluates calibration ownership and scene-wide safety vetoes first, then projects both the damped Kalman prediction (`ref_xy`) and the un-extrapolated last position (`last_xy`) into `eff_capture_mono` pixel space. In `WILDLIFE` mode, `_select_target_candidate()` enforces an anisotropic elliptical pixel gate (`gx <= 220 px`, tighter vertical `gy` in `[45, 110] px` using `dt_eff = min(dt_gap, 0.65 s)`) plus a radial range-consistency gate (`|ΔR| <= 6.0 * dt_eff + max(1.6, 0.15 * R)`), preventing multi-deer herd swaps across different ranges while still following radial charges and sudden stops. `ARUCO` mode retains symmetric circular gating.
* **World-Space Confirmation:** `tentative_target` stores world `(world_pan, world_tilt)` and `capture_mono` so confirmation streaks are unaffected by homing or panning slews across a `350 ms` scan gap.

### 5.5 Aerodynamic Drag Ballistics & 2D Impact Fitter
`compute_drag_ballistics()` computes projectile Time of Flight ($\text{ToF}$) and exact analytical quadratic-drag gravity drop (matching a full 2D numerical ODE `simulate_ground_impact_2d()` to centimeters at `40+ yd`), plus velocity lead and mechanical trim (`get_ballistics_params()` automatically applies `IMPACT_CAL` values when locked):

$$\text{ToF} = \frac{e^{k \cdot R} - 1}{k \cdot v_0}, \qquad \text{drop}(R) = \frac{g \cdot \cos(\theta_{\text{tilt}})}{4 k^2 v_0^2} \left(e^{2 k R} - 2 k R - 1\right), \qquad \Delta\theta_{\text{drop}} = \frac{\text{drop}(R)}{R} \times 1000 \quad [\text{mrad}]$$

`fit_ballistics_2d()` solves `(muzzle_velocity_m_s, drag_k, tilt_calibration_trim_mrad)` in pure NumPy via multi-start Levenberg-Marquardt against `simulate_ground_impact_2d()` from 2–4 marked impact shots.

$$\theta_{\text{lead,pan}} = v_{\text{pan}} \cdot \text{ToF}, \qquad \theta_{\text{lead,tilt}} = v_{\text{tilt}} \cdot \text{ToF}$$

---

## 6. Zero-Config Site Self-Calibration & Web Verification (`site_calibration.py`, `web/`)

`SiteCalibrationManager` eliminates per-location edits to `config.yaml` using camera-only software calibration persisted via power-loss-safe atomic writes (`fsync` + `.bak` fallback) in `site_calibration.json`:

1. **Manual Daylight Boot Sweep:** Disabled on boot by default (`auto_boot_sweep=False`) so unattended reboots never move the turret. Triggered manually via **`Boot Sweep`**, it runs a 7-stop pan sweep (`-750` to `+750 mrad` at `tilt = 0`) using shadow-invariant Lab ground clustering (`0.20×` `L*` weight) with a NoIR cool-sky guard (`B >= R - 4` so bright pink sunlit grass never triggers `SKY`) to map `yard_top_profile` and estimates `roll_mrad` from vertical edges. If daylight is insufficient, it aborts immediately, returns to `(0, 0)`, and does **not** reschedule.
2. **Exact Projective `5'9"` (`1.7526 m`) Walk-Test Fit:** Disarms the turret (`OFF`, `request_trigger(0)`, `clear_motion()`, `request_setpoint(cur_pan, 0)`), consumes barrel-masked standing `PERSON` boxes (`bh/bw >= 1.30`, unclipped, `bh >= 30`), and solves `(camera_mount_height_m, ground_slope_mrad)` using **6 convex Huber IRLS iterations followed by 4 redescending Tukey biweight polish iterations** with depth weighting (`sqrt(Z / 10)`), zeroing out high-leverage crouched/corrupted samples:
   $$\frac{1}{Z_i} = \frac{\tan(\theta_{\text{feet}, i}) - \tan(\theta_{\text{head}, i})}{H_{\text{op}}}, \qquad \tan(\theta_{\text{feet}, i}) = \tan(s) + H_{\text{cam}} \cdot \frac{1}{Z_i}$$
3. **Landmark Range Pinning (`Pin Range` / `LANDMARK_PIN`):** `set_landmark_pin()` lets an operator click any ground-contact landmark at a known distance (`5–150 m`, `35–45 yd` ideal) on the video feed to lock `ground_slope_mrad` directly (`metric_source = "LANDMARK_PIN"`) and persist `landmark_pin` in `site_calibration.json`. When a Walk-Test is run later, the saved pin is included as a `4.0×` weighted far-range anchor.
4. **Passive Stadia-to-Ground Convergence:** On an uncalibrated new site, `get_ground_plane_params()` returns `use_ground_range = False` (stadia-only ranging with far-ground-edge `ABOVE_HORIZON` active) while `observe_passive_wildlife()` accumulates `(1 / stadia_range_m, tan(dep_feet))` observations and promotes to `"PASSIVE_STADIA"` once `>= 15` points span `>= 5.0 m` (`rms <= 35 mrad`). Once calibrated, `evaluate_ground_plane()` fuses ground-plane and stadia ranges via **inverse-variance weighting** (`rel_sigma_gnd = 0.015 / net_dep_rad` vs `rel_sigma_stadia = 0.18`).
5. **All-in-One Shoot & Walk Ballistic + Site Calibration (`IMPACT_CAL`):**
   * Guides the operator through 2–4 elevation stops (`-80, -35, +15, +60 mrad` default) with a hard `2.0 s` range-clear safety interlock (blocks firing if any `PERSON`/`VEHICLE` is seen), immediate post-shot disarm (`T 0`) + level to `tilt = 0`, and standing-person impact marking (`mark_ballistic_impact`).
   * **Optional Ground-Truth Rangefinder Input (`range_m`):** Entering the measured distance from the impact site to the turret uses ground-truth slant range directly in `fit_ballistics_2d()`, injects a `4.0×` weighted `(1/R, tan(dep))` anchor into `fit_ground_plane_huber()`, and automatically populates `landmark_pin` from the farthest measured impact (covering Pin Range in one pass). Without a rangefinder, standing `PERSON` detections during the walkout solve site height/slope and fused impact ranges automatically.
6. **Web Console API & Mobile/Desktop UI (`web/app.py`, `templates/index.html`):**
   * Authenticated `/api/site_calibration` (`GET`/`POST`) exposes site metrics, active ballistics, `yard_top_profile`, `landmark_pin`, and `ballistic_cal` state, and handles `ballistic_start`, `ballistic_fire`, `ballistic_mark` (optional `range_m`), `ballistic_skip`, `ballistic_finish`, `walk_start`, `walk_finish`, `sweep`, `pin_landmark`, `clear_landmark`, `cancel`, and `reset`.
   * The mobile-friendly console keeps only header toggles (**`Night Arm`**, **`Verify Grid`**, fullscreen) and mode controls on the main screen (leaving the video HUD completely unobstructed), surfaces context-only wizard banners while calibrating, and organizes all tools into a collapsible 3-tab drawer (**Calibrate**, **Diagnostics**, **Settings**).

---

## 7. Automatic Pre-Move Visual Home Re-Zeroing (`home_rezero.py`)

Because the ESP32 step counter is open-loop, `VisualHomeRezeroManager` provides closed-loop return-to-home verification with **zero idle compute** and no manual snapshot step:

1. **Lazy Pre-Move Frame Capture:** While stationary at `(0, 0)`, `VisualHomeRezeroManager` performs no image downscaling. The instant a target locks or the turret departs home (`|pan| > 5`, `|tilt| > 5`, or `hw_moving`), it calls `lores_ring.get_last_stationary_home()` to grab the crisp pre-acceleration frame immediately preceding departure and converts that single frame once to `640×360` grayscale.
2. **Site-Agnostic Background Matching (`measure_home_shift_mrad()`):** When the turret returns to `(0, 0)` and settles (`0.40 s`), normalized cross-correlation (`TM_CCOEFF_NORMED`) with quadratic sub-pixel peak refinement measures `(corr_pan_mrad, corr_tilt_mrad)`. Only the rigidly mounted right-side barrel (`x > 75%`) is masked out (preventing a false `(0, 0)` correlation peak); the full vertical frame is used with no hardcoded porch-rail crop.
3. **Drift Threshold & Anti-Random-Walk Anchor Retention:**
   * **`<= 3.0 mrad` (`~1.6 px`):** Verified OK. If the residual is `1.5–3.0 mrad` with high correlation (`>= 0.85`) and age `<= 10 min`, the frozen anchor is **retained** for the next excursion so consecutive sub-threshold slips sum and trigger correction instead of random-walking off home.
   * **`> 3.0 mrad` (with `corr >= 0.65` and within `±350 mrad` pan / `±175 mrad` tilt):** Takes temporary motion ownership (`is_motion_owned() == True`), commands up to `2` corrective `P` nudges to cancel the offset, and sends `HOME_ZERO` (`H`) to lock the ESP32 back to true physical `(0, 0)`, raising a `HOME RE-ZEROED` alert.
   * **Safety & Preemption:** Any new wildlife lock, switch to `OFF`, or active site calibration immediately aborts correction and yields control. Sensor switches (`DAY_12MP <-> DUSK_3MP`) or serial disconnects invalidate the reference.

---

## 8. Solar-Elevation Daylight Safety Gate (`daylight_gate.py`)

`DaylightSafetyGate` prevents accidental daytime live-fire while leaving the turret in `ARMED` mode 24/7:

* Resolves site coordinates in the background and computes live solar elevation (`sun_elevation_deg`) plus the next dusk/dawn transition (`next_transition_unix`).
* When **`Night Arm: ON`** (`night_only_arm: true`, toggled via `POST /api/mode`), `ARMED` mode transitions to `armed_substate = "NIGHT_SCHEDULE"` during daylight (tracking stays active, but `motion_servo.py` locks out `T 1` solenoid firing until dusk) and fails safe (`daylight_standby = True`) if location or clock sync is unavailable (`LOCATION_UNKNOWN` / `CLOCK_UNSYNCED`).
* Switching to **`Night Arm: 24H`** (`night_only_arm: false`) permits live fire at any solar elevation.

---

## 9. 50 Hz Latency-Aware Motion Servo & Firing Gates (`motion_servo.py`)

Every `20 ms` (`motion_loop_interval_sec = 0.020`), `motion_servoing_worker()` executes:

1. **Calibration & Home Re-Zero Yield:** If `state.site_calibration.is_motion_owned()` is `True`, immediately disarms trigger, stops velocity tracking, resets the Kalman filter, and yields the command bus. During idle auto-home, if `state.home_rezero.is_motion_owned()` is `True`, `MotionServo` yields so it never fights corrective re-zero nudges before `H` fires (while live target acquisition always preempts re-zeroing).
2. **Latency-Aware Coasting & Horizon Expiry (Driven by `capture_age`):**
   * `npu_lat_sec = state.get_npu_latency_sec()`.
   * `effective_decay_onset = max(coast_decay_onset_sec, npu_lat_sec + 0.25)` and `effective_coast_horizon = max(coast_max_horizon_sec, npu_lat_sec + 1.0)`.
   * Beyond `effective_decay_onset`, commanded velocities decay exponentially ($e^{-\lambda \cdot (\text{capture\_age} - t_{\text{onset}})}$); beyond `effective_coast_horizon`, the primary target clears and the Kalman filter resets.
3. **Range-Specific Site-Calibrated Elevation Ceiling (`WILDLIFE` Only):** Before adding ballistic drop and trim, `motion_servo.py` clamps target `base_tilt + lead_tilt` against `compute_target_elevation_ceiling_mrad(current_range_m, metric_optics, max_deer_height_m=cfg.wildlife.max_animal_height_m, far_ground_mrad=yard_top_mrad)` (elevation-positive turret coordinates) and zeroes upward Kalman velocity via `kf.clamp_position()` if clamped—preventing upward slews into eaves or sky on both elevated (`~2.3 m`) and sawhorse (`~1.0 m`) mounts while leaving `ARUCO` unconstrained.
4. **Dual-Mode Hysteresis (`P` vs. `V`), Ballistic Coast Guard & Tilt Deadband Hysteresis:**
   * **Mode 1 — Ballistic Setpoint (`P <pan> <tilt>`):** Engages when radial error exceeds `ballistic_acquire_mrad` (`120 mrad`), or aborts continuous pursuit if error exceeds `ballistic_abort_mrad` (`260 mrad`). During extended dropouts (`capture_age > effective_decay_onset + 0.35`), holds the converged wait setpoint instead of issuing repeated blind slews.
   * **Mode 2 — Continuous Velocity Pursuit (`V <pan_s> <tilt_s>`):** Throttled to `<= 25 Hz` (`setpoint_min_interval_sec = 0.040`) with `latency_scale = max(0.65, min(1.0, 1.0 - 1.5 * max(0.0, npu_lat_sec - 0.160)))`:
     * **Pan (policy-driven `pan_enter_deadband_mrad` / `pan_exit_deadband_mrad` hysteresis):** `kp = 1.30` (`<= 25 mrad`) / `2.00` (`> 25 mrad`), `kv = 0.65` / `0.85`, clamped to **`±850 mrad/s`**, eliminating close-range grazing bursts.
     * **Tilt (policy-driven `tilt_enter_deadband_mrad` / `tilt_exit_deadband_mrad` hysteresis):** `kp = 1.05` (`<= 25 mrad`) / `1.45` (`> 25 mrad`), `kv = 0.40` / `0.55`, clamped to **`±300 mrad/s`**, eliminating vertical chatter during stationary grazing.
5. **Latency-Aware Slew-Gated Firing Interlock (`T 1`):** Trigger engagement requires **all** of:
   * Mode is `ARMED` (`cfg.web.armed_allowed == True` **and** `state.daylight_gate.is_live_fire_allowed() == True`) or `CALIBRATE` (`primed == True`).
   * Serial link connected and target range within `[min_valid_range_m, max_engage_range_m]`.
   * `capture_age <= fire_data_freshness_sec + max(0.160, npu_lat_sec + 0.080)` **and** arrival gap `time_since_seen <= max(fire_data_freshness_sec, npu_lat_sec + 0.120)`.
   * Radial aim error `<= fire_deadband_mrad` (or `calibrate_deadband_mrad` in `CALIBRATE`).
   * Total barrel slew speed `< max_fire_slew_speed_mrad_s`.
6. **Idle Auto-Home:** After `home_timeout_sec` with no active target, commands `P 0 0` (re-issuing every `2.0 s` if stopped off-home).
