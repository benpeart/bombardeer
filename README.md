# Bombardeer — Autonomous Vision-Guided Wildlife Deterrent Turret

**Bombardeer** is an open-source, vision-guided autonomous deterrent turret designed to protect yards, gardens, orchards, and agricultural property from intrusive wildlife (such as deer) using non-lethal air/paintball deterrence.

<img src="images/bombardeer.jpg" alt="Bombardeer: Autonomous Vision-Guided Deterrent Turret" width="480" />

The system splits high-level perception and ballistic trajectory planning from real-time motor pulse generation across two specialized processors:

1. **Raspberry Pi 5 + Hailo-8 NPU (26 TOPS) + IMX708 Wide NoIR Camera:** Captures dual-resolution `12 MP` Day / `3 MP` Dusk video into a unified `LoresFrameRing`, runs horizon-tiled MegaDetector v6 (`MDV6-yolov9-c-1280`) neural inference, enforces multi-layer human/vehicle safety vetoes and solar-elevation **Night-Only Arming**, solves 3D range and exact quadratic-drag ballistics, automatically verifies and re-zeros physical home `(0, 0)` on return, and hosts a mobile-friendly `1280×720` live HUD web console.
2. **ESP32 Motion Controller + Dual TMC2209 Stepper Drivers:** Executes hardware-timer trapezoidal step profiles (`FastAccelStepper`) over a `921,600` baud milliradian (`mrad`) UART link with early StealthChop → SpreadCycle handoff (`TPWMTHRS=1200`), drives the 24V Heschen firing solenoid with hardware pulse/cooldown cutoffs, and supports instant manual override via a Bluetooth Xbox Series X/S controller.

---

## High-Level System Architecture

```text
+-----------------------------------------------------------------------+
|                           Raspberry Pi 5                              |
|  - VisionMain (Cores 0-2): PiSP 12MP/3MP, LoresFrameRing, Calibration |
|    & Automatic Visual Home Re-Zeroing                                 |
|  - HudEncoder (Core 1): Client-Aware 1280x720 HUD Overlay & JPEG      |
|  - VidRecorder (Core 1): 1280x720 Pre/Post-Roll Event Archiver        |
|  - HailoNPUProc (Core 2): Spawned MDv6 1280x1280 Inference via SHM    |
|  - MotionServo & TurretSerial (Core 3): 50 Hz Loop & 921.6k UART      |
|  - Gunicorn + Flask Web Console: Basic Auth, /api/*, /video_feed      |
+-----------------------------------------------------------------------+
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
├── README.md                      # Project overview & documentation index
├── src/main.cpp                   # ESP32 real-time stepper, solenoid & Xbox firmware
├── docs/                          # Hardware, serial protocol, ESP32 & Pi 5 guides
├── tools/                         # Manual & camera-verified pan drift test scripts
└── RPI/
    ├── bombardeer.py              # Gunicorn WSGI entrypoint & CLI runner
    ├── config.yaml                # Camera, optics, ballistics, control, wildlife & storage defaults
    ├── site_calibration.json      # Persisted site geometry, landmark pin & ballistic fit
    ├── static/                    # Favicons (ICO/SVG/PNG) & site.webmanifest
    ├── systemd/bombardeer.service # systemd unit (Type=notify, WatchdogSec=15, [::]:5000)
    ├── tests/                     # Offline & on-device pytest regression suite
    └── bombardeer_pkg/
        ├── control/               # Exact drag ballistics, Kalman, site/ballistic cal, home re-zero, daylight gate & 50 Hz servo
        ├── hardware/              # PiSP camera pipeline, LoresFrameRing, non-reset UART & MP4 recorder
        ├── perception/            # ArUco detector, HailoNPUProc IPC & multi-tile MDv6 decoder/vetoes
        └── web/                   # Flask Basic-Auth REST API & mobile-friendly 3-tab HUD console
```

---

## Key Capabilities & Calibration

* **All-in-One Shoot & Walk Calibration:** Fire 2–4 test elevation stops from your phone and walk to each impact. Optionally enter the laser-rangefinder distance back to the turret to auto-anchor `landmark_pin` and jointly solve mount height, ground slope, muzzle velocity (`v0`), `drag_k`, and `tilt_calibration_trim_mrad` in one pass.
* **No-Fire Site Tools:** Keep standalone **Walk Cal (`5'9"`)**, **Pin Range**, and manual daylight **Boot Sweep** for quick silent relocations, verified live with the header **`Verify Grid`** overlay.
* **Closed-Loop Return-to-Home Resilience:** `LoresFrameRing` + `VisualHomeRezeroManager` grabs the pre-move stationary frame on departure and automatically nudges + sends ESP32 `H` if return drift exceeds `3.0 mrad`, with anti-random-walk anchor retention.
* **Multi-Layer Safety Model:** Scene-wide `PERSON`/`VEHICLE` vetoes (`T 0` + immediate lock abort), pre-NMS barrel exclusion mask, solar-elevation **Night-Only Arming** (`DaylightSafetyGate`), non-droppable `X` emergency halt, `500 ms` serial watchdog, `2,000 ms` hardware solenoid cutoff, and instant Xbox BLE override.

---

## Documentation Index

| Document | Scope |
| :--- | :--- |
| [`docs/HARDWARE_BUILD.md`](docs/HARDWARE_BUILD.md) | Bill of Materials, `24V` PSU sizing, gear ratios, camera-to-bore geometry, wiring & safe power-up |
| [`docs/SERIAL_PROTOCOL.md`](docs/SERIAL_PROTOCOL.md) | `921,600` baud milliradian UART protocol (`P`, `V`, `X`, `T`, `H`, `Y`, `S`), non-reset discipline & `TurretCommandBus` |
| [`docs/ESP32_DESIGN.md`](docs/ESP32_DESIGN.md) | ESP32 firmware architecture, TMC2209 tuning (`1,400 mA`, `TPWMTHRS=1200`), `FastAccelStepper` profiles & Xbox override |
| [`docs/ESP32_DEPLOY_DEBUG.md`](docs/ESP32_DEPLOY_DEBUG.md) | PlatformIO build/flash, USB serial verification, Xbox pairing, pan drift testing & troubleshooting |
| [`docs/RPI_DESIGN.md`](docs/RPI_DESIGN.md) | Pi 5 multi-core architecture, `LoresFrameRing`, Kalman filter, exact quadratic-drag ballistics, Shoot & Walk cal, home re-zero & daylight gate |
| [`docs/RPI_DEPLOY_DEBUG.md`](docs/RPI_DEPLOY_DEBUG.md) | Pi 5 OS/PCIe Gen 3/HailoRT setup, deployment, Shoot & Walk / Walk Cal / Pin Range runbooks, Verify Grid & troubleshooting |
| [`docs/WILDLIFE_PERCEPTION.md`](docs/WILDLIFE_PERCEPTION.md) | PiSP `12 MP`/`3 MP` pipeline, Hailo-8 single-in-flight IPC, horizon-anchored tile packing & 5-gate safety veto funnel |
| [`tools/test_pan_drift.md`](tools/test_pan_drift.md) | Manual serial round-trip pan slew repeatability test (`tools/test_pan_drift.py`) |
| [`tools/test_pan_drift_auto.md`](tools/test_pan_drift_auto.md) | Automated camera-verified sub-pixel pan drift test (`tools/test_pan_drift_auto.py`) |

---

## ⚠️ Safety Disclaimer

This project is intended strictly for agricultural property management and non-lethal wildlife deterrence. Ensure all hardware deployment complies with local laws and ordinances. Always verify mechanical endstops, configure a strong `BOMBARDEER_PASS` credential, and confirm a clear line of sight before arming the turret.
