# Bombardeer — Autonomous Vision-Guided Wildlife Deterrent Turret

**Bombardeer** is an open-source, vision-guided autonomous deterrent turret designed to protect yards, gardens, orchards, and agricultural property from intrusive wildlife (such as deer) using non-lethal air/paintball deterrence.

<img src="images/bombardeer.jpg" alt="Bombardeer: Autonomous Vision-Guided Deterrent Turret" width="480" />

The system splits high-level perception and ballistic trajectory planning from real-time motor pulse generation across two specialized processors:

1. **Raspberry Pi 5 + Hailo-8 NPU (26 TOPS) + IMX708 Wide NoIR Camera:** Captures dual-resolution `12 MP` Day / `3 MP` Dusk video, runs horizon-anchored MegaDetector v6 (`MDV6-yolov9-c-1280`) neural inference with strict single-in-flight IPC, enforces scene-wide human/vehicle safety vetoes and solar-elevation daylight lockouts, performs zero-config site self-calibration and automatic visual home re-zeroing, computes inverse-variance range fusion and aerodynamic drag ballistics, and hosts a password-protected `1280×720` live Heads-Up Display (HUD) web console.
2. **ESP32 Motion Controller + Dual TMC2209 Stepper Drivers:** Executes hardware-timer trapezoidal step profiles (`FastAccelStepper`) over a `921,600` baud milliradian (`mrad`) UART link, drives the 24V Heschen firing solenoid with hardware pulse/cooldown cutoffs, and supports instant manual override via a Bluetooth Xbox Series X/S controller.

---

## High-Level System Architecture

```text
+-----------------------------------------------------------------------------+
|                               Raspberry Pi 5                                |
|  - VisionMain (Cores 0-2): PiSP 12MP/3MP Capture, LoresFrameRing, ISP Ctrl, |
|    SiteCalibrationManager & VisualHomeRezeroManager                         |
|  - HudEncoder (Core 1): Client-Aware 1280x720 HUD Overlay & JPEG            |
|  - VidRecorder (Core 1): 1280x720 Pre/Post-Roll Event Archiver              |
|  - HailoNPUProc (Core 2): Spawned MDv6 1280x1280 Inference via SHM          |
|  - MotionServo & TurretSerial (Core 3): 50 Hz Loop & 921.6k UART            |
|  - Gunicorn + Flask Web Console: Basic Auth, /api/mode,                     |
|    /api/site_calibration, /api/health, /video_feed                          |
+-----------------------------------------------------------------------------+
                                       |
                                       |  Bidirectional UART (921,600 Baud, 8N1)
                                       |  Milliradian Commands & State Telemetry
                                       v
+-----------------------------------------------+     +-----------------------------+
|            ESP32 Microcontroller              |<----|  Xbox Series X Controller   |
|  - FastAccelStepper Hardware Pulse Timers     |     |     (Bluetooth Manual)      |
|  - TMC2209 Single-Wire UART Driver Control    |     +-----------------------------+
|  - Solenoid Timing & Hard Cutoff Watchdogs    |
+-----------------------------------------------+
         /              |              \
        v               v               v
+--------------+ +--------------+ +--------------------+
| TMC2209 Pan  | | TMC2209 Tilt | | 24V Firing Circuit |
| Stepper Axis | | Stepper Axis | | Heschen Solenoid   |
+--------------+ +--------------+ +--------------------+
```

---

## Repository Layout

```text
bombardeer/
├── bombardeer.py                  # Gunicorn WSGI entrypoint & CLI runner
├── config.yaml                    # Camera, optics, ballistics, control, wildlife & storage config
├── pytest.ini                     # Pytest configuration (pythonpath = ., testpaths = tests)
├── site_calibration.json          # Persisted site calibration (far ground edge, roll, height, slope, pin)
├── MDV6-yolov9-c-1280.hef         # Compiled Hailo-8 MegaDetector v6 model (gitignored)
├── static/                        # Multi-format favicons (ICO/SVG/PNG) & site.webmanifest
├── systemd/
│   └── bombardeer.service         # systemd unit (Type=notify, WatchdogSec=15, [::]:5000)
├── docs/                          # Full hardware, protocol, ESP32 & Raspberry Pi documentation
├── tools/                         # Manual & camera-verified pan drift test scripts and runbooks
├── tests/                         # Offline & on-device pytest regression suite
└── bombardeer_pkg/
    ├── config.py                  # Typed YAML + environment loader
    ├── state.py                   # SystemState (4 segregated lock planes) & TurretCommandBus
    ├── utils.py                   # CPU core affinity, sd_notify & audit snapshot writer
    ├── control/                   # Ballistics, Kalman, SiteCalibration, HomeRezero, DaylightGate & 50 Hz servo
    ├── hardware/                  # PiSP camera pipeline, LoresFrameRing, non-reset UART & MP4 recorder
    ├── perception/                # ArUco detector, HailoNPUProc IPC & multi-tile MDv6 decoder/vetoes
    └── web/                       # Flask Basic-Auth REST API, /static/* assets & 1280x720 MJPEG HUD
```

---

## Physical Build & Kinematic Summary

* **Pan Axis (`6.65:1` Timing Belt Reduction):** `246T / 37T` GT2 belt drive (`3.3861 steps/mrad` at `16×` microstepping), tuned to **`~1,004 mrad/s` (`3,400 Hz`)** max speed and **`6,000 steps/s²`** acceleration across a `±180°` (`±3,141 mrad`) envelope with `1,400 mA` RMS run current and early `TPWMTHRS=1200` SpreadCycle handoff to prevent mid-slew step loss.
* **Tilt Axis (`50:1` Anti-Backdrive Worm Drive):** Single-start `50T / 1T` worm gear (`25.4648 steps/mrad` at `16×` microstepping), self-locking against gravity with `±22.5°` (`±392 mrad`) firmware travel limits.
* **Power System:** `24V` DC rail (`6A` minimum / `10A` recommended; `15A` IP67 for outdoor/IR expansion) feeding both steppers, the 24V solenoid, and regulated `5V` buck rails for the Pi 5 + Hailo-8 (`~4.0–4.3A` worst-case simultaneous draw).
* **Optical Baseline, Site Self-Calibration & Visual Re-Zeroing:** The IMX708 Wide NoIR camera is mounted **`170 mm` left** and **`60 mm` below** the barrel centerline (`f = 540.4 px` in canonical `1280×720` space, `1.850 mrad/px`). `SiteCalibrationManager` calibrates yard slope, mount height, roll, and far ground edge via manual daylight **Boot Sweep**, `5'9"` **Walk to Calibrate**, single-click **Pin Range** landmark anchoring, or passive convergence, fusing ground-plane and stadia range via inverse-variance weighting (`3–75 m`) with drag ballistics (`v0 = 85.0 m/s`, `k = 0.0128`). `VisualHomeRezeroManager` automatically verifies and re-zeros physical `(0, 0)` after return-to-home moves using the pre-move frame from `LoresFrameRing`.
* **Firing Mechanism:** 24V Heschen push-pull solenoid (`60 ms` pulse / `190 ms` cooldown, `4.0 BPS` max, `2,000 ms` hardware cutoff) gated by latency-aware capture freshness, aim deadband (`<= 40 mrad`), effective engagement range (`<= 40.0 m`), barrel slew speed (`< 180 mrad/s`), and the solar-elevation `DaylightSafetyGate`.

---

## ESP32 vs. Raspberry Pi Responsibilities

| Concern | Raspberry Pi 5 (`bombardeer_pkg/`) | ESP32 Firmware (`ESP32/`) |
| :--- | :--- | :--- |
| **Primary Role** | Perception, world-space tracking, site calibration, visual home re-zero, ballistics, safety vetoes, web HUD, video archiving | Deterministic pulse generation, driver current/microstep management, hardware cutoffs |
| **Control Loop Rate** | `14.4–30 Hz` vision pipeline + `50 Hz` (`20 ms`) motion servo | Hardware timer interrupts (`6k–50k steps/s²` trapezoidal ramps) + `20 Hz` telemetry |
| **Coordinate Frame** | World-space & canonical `1280×720` image coordinates (`mrad`, `mrad/s`) | Mechanical step coordinates translated from incoming `mrad` / `mrad/s` packets |
| **Safety & Overrides** | Scene-wide person/vehicle veto, pre-NMS barrel mask, `DaylightSafetyGate`, `BOMBARDEER_PASS` auth gate, range/slew firing gates | Tilt/pan step limits, `500 ms` serial link watchdog, `2,000 ms` solenoid hardware cutoff, Xbox Bluetooth manual override |
| **Link & Persistence** | Clears `DTR`/`RTS` and disables `HUPCL` on `/dev/serial/by-id/` so restarts never reset MCU; sends `H` after visual home drift correction | Holds mechanical `(0, 0)` home across Pi service restarts; `'A'` button or serial `H` re-zeros origin |

---

## Operational Modes & Safety Model

The Web Console (`http://<pi-ip>:5000`) enforces a four-stage state machine and physical-style flip cover before live firing is permitted:

1. **`OFF` (OFF / SAFE):** Turret motors halted (`X`), solenoid disarmed (`T 0`), passive perception and HUD monitoring active.
2. **`ON` (TRACKING / SAFE):** Closed-loop pursuit active (`P` / `V` commands), solenoid locked out (`T 0`).
3. **`CALIBRATE` (1-SHOT):** Single-shot calibration/test mode (`PRIMED` -> fires one pulse on alignment, then locks until manually re-primed).
4. **`ARMED` (ARMED / LIVE):** Autonomous live-fire mode. Requires:
   * A non-default `BOMBARDEER_PASS` environment variable set in `/etc/systemd/system/bombardeer.service.d/override.conf` (otherwise `/api/mode` refuses `ARMED` with `HTTP 403`).
   * Lifting the virtual safety cover in the UI and confirming `ARM LIVE` within `4.0 s`.
   * **Night-Only Arming (`DaylightSafetyGate`):** When `Night Arm: ON`, `ARMED` enters `ARMED (NIGHT SCHEDULE)` during daylight (tracking remains active while live firing is locked out until dusk); switch to `24H` for daytime live fire.
   * **Scene-Wide Safety Veto:** Any non-barrel `PERSON` (`>= 0.48`) or `VEHICLE` (`>= 0.35`) detected anywhere in the frame immediately rejects animal detections, aborts active locks, and commands `T 0`.

---

## Documentation Index

| Document | Scope |
| :--- | :--- |
| [`docs/HARDWARE_BUILD.md`](docs/HARDWARE_BUILD.md) | Complete Bill of Materials (BOM), `24V` power sizing, mechanical assembly, wiring schematics, and power-up checks |
| [`docs/SERIAL_PROTOCOL.md`](docs/SERIAL_PROTOCOL.md) | Shared `921,600` baud ASCII UART protocol (`P`, `V`, `X`, `T`, `H`, `Y`, `S`), `TurretCommandBus` priorities, and non-reset serial rules |
| [`docs/ESP32_DESIGN.md`](docs/ESP32_DESIGN.md) | ESP32 firmware architecture, `FastAccelStepper` profiles, TMC2209 UART tuning, solenoid state machine, and Xbox override |
| [`docs/ESP32_DEPLOY_DEBUG.md`](docs/ESP32_DEPLOY_DEBUG.md) | PlatformIO build/flash instructions, USB serial testing, pan drift verification, TMC2209 troubleshooting, and polarity checks |
| [`docs/RPI_DESIGN.md`](docs/RPI_DESIGN.md) | Raspberry Pi 5 multi-core/multi-process architecture, `LoresFrameRing`, Kalman filter, site calibration, visual home re-zeroing, daylight gate, drag ballistics, and 50 Hz servo |
| [`docs/RPI_DEPLOY_DEBUG.md`](docs/RPI_DEPLOY_DEBUG.md) | Pi 5 OS/PCIe Gen 3/HailoRT installation, Gunicorn + `systemd` deployment, Walk-Test / Pin Range calibration, Wi-Fi AP fallback, and package debugging |
| [`docs/WILDLIFE_PERCEPTION.md`](docs/WILDLIFE_PERCEPTION.md) | PiSP `12 MP` Day / `3 MP` Dusk dual-stream capture, Hailo-8 single-in-flight IPC, horizon-anchored multi-tile NPU scanning, and 5-gate safety veto funnel |
| [`tools/test_pan_drift.md`](tools/test_pan_drift.md) | Manual serial round-trip pan slew repeatability test (`tools/test_pan_drift.py`) |
| [`tools/test_pan_drift_auto.md`](tools/test_pan_drift_auto.md) | Automated camera-verified sub-pixel pan drift test (`tools/test_pan_drift_auto.py`) |

---

## ⚠️ Safety Disclaimer

This project is intended strictly for agricultural property management and non-lethal wildlife deterrence. Ensure all hardware deployment complies with local laws and ordinances. Always verify mechanical endstops, configure a strong `BOMBARDEER_PASS` credential, and confirm a clear line of sight before arming the turret.