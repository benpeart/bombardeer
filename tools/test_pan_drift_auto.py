#!/usr/bin/env python3
"""Automated camera-verified round-trip pan drift test for Bombardeer (Pi 5)."""

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
import serial
from picamera2 import Picamera2

FOCAL_LENGTH_PX = 540.4
FRAME_W, FRAME_H = 1280, 720
DEFAULT_PORTS = (
    "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0",
    "/dev/ttyUSB0",
    "/dev/ttyACM0",
    "/dev/ttyUSB1",
)


def find_port(explicit: str | None) -> str:
    if explicit:
        return explicit
    for p in DEFAULT_PORTS:
        if os.path.exists(p):
            return p
    sys.exit("No ESP32 serial port found. Pass --port explicitly.")


def read_telemetry(ser: serial.Serial, timeout: float = 0.2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        parts = raw.decode("ascii", errors="ignore").strip().split()
        if len(parts) == 6 and parts[0] == "S":
            try:
                return tuple(int(x) for x in parts[1:])
            except ValueError:
                continue
    return None


def move_and_wait(ser: serial.Serial, pan: int, tilt: int, timeout: float = 8.0):
    ser.write(f"P {pan} {tilt}\n".encode("ascii"))
    ser.flush()

    t_start = time.monotonic()
    saw_motion = False
    prev_t, prev_pan, peak_v = None, None, 0.0

    while time.monotonic() - t_start < timeout:
        tel = read_telemetry(ser, timeout=0.15)
        if tel is None:
            continue
        now = time.monotonic()
        _, cur_pan, cur_tilt, _, moving = tel
        if moving:
            saw_motion = True
        if prev_t is not None and (now - prev_t) > 0.02:
            peak_v = max(peak_v, abs(cur_pan - prev_pan) / (now - prev_t))
        prev_t, prev_pan = now, cur_pan

        if abs(cur_pan - pan) <= 3 and abs(cur_tilt - tilt) <= 3 and not moving and (saw_motion or (now - t_start) > 0.25):
            return time.monotonic() - t_start, peak_v
    raise TimeoutError(f"Timed out waiting for P({pan}, {tilt})")


def capture_gray(cam: Picamera2, n_avg: int = 3) -> np.ndarray:
    """Captures and averages n_avg frames to suppress night IR sensor noise."""
    acc = None
    for _ in range(n_avg):
        frame = cam.capture_array()
        gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY) if frame.ndim == 3 else frame
        acc = gray.astype(np.float32) if acc is None else acc + gray.astype(np.float32)
    return (acc / n_avg).astype(np.uint8)


def measure_shift_px(ref_gray: np.ndarray, cur_gray: np.ndarray):
    """
    Matches an inset background template (excluding barrel on right & rail at bottom)
    inside the current frame with quadratic sub-pixel peak refinement.
    Returns (dx_px, dy_px, corr_score).
    """
    h, w = ref_gray.shape[:2]
    # Search ROI: excludes barrel (x > 0.75*w) and lower porch rail (y > 0.72*h)
    rx1, rx2 = int(0.05 * w), int(0.75 * w)
    ry1, ry2 = int(0.08 * h), int(0.72 * h)

    # Inset template margin allows unambiguous detection of up to +-120 px (~220 mrad) slip
    mx, my = 120, 60
    tx1, tx2 = rx1 + mx, rx2 - mx
    ty1, ty2 = ry1 + my, ry2 - my

    tpl = ref_gray[ty1:ty2, tx1:tx2]
    search = cur_gray[ry1:ry2, rx1:rx2]
    res = cv2.matchTemplate(search, tpl, cv2.TM_CCOEFF_NORMED)
    _, max_val, _, max_loc = cv2.minMaxLoc(res)
    ix, iy = max_loc

    # Sub-pixel parabolic refinement around peak
    sub_x, sub_y = float(ix), float(iy)
    if 0 < ix < res.shape[1] - 1:
        denom = res[iy, ix - 1] - 2.0 * res[iy, ix] + res[iy, ix + 1]
        if abs(denom) > 1e-6:
            sub_x += 0.5 * (res[iy, ix - 1] - res[iy, ix + 1]) / denom
    if 0 < iy < res.shape[0] - 1:
        denom = res[iy - 1, ix] - 2.0 * res[iy, ix] + res[iy + 1, ix]
        if abs(denom) > 1e-6:
            sub_y += 0.5 * (res[iy - 1, ix] - res[iy + 1, ix]) / denom

    # Positive dx means scene shifted right -> turret drifted left (+pan)
    dx_px = sub_x - mx
    dy_px = sub_y - my
    return dx_px, dy_px, float(max_val)


def main():
    ap = argparse.ArgumentParser(description="Automated camera-verified pan drift test")
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--pan", type=int, default=750, help="Slew amplitude in mrad")
    ap.add_argument("--tilt", type=int, default=-200, help="Tilt during outer stop in mrad")
    ap.add_argument("--cycles", type=int, default=3, help="Bidirectional round-trip cycles")
    ap.add_argument("--max-drift-px", type=float, default=3.0, help="Pass threshold in pixels")
    ap.add_argument("--zero", action="store_true", help="Zero coordinates ('H') before baseline")
    args = ap.parse_args()

    port = find_port(args.port)
    cam = Picamera2()
    cam.configure(cam.create_video_configuration(main={"size": (FRAME_W, FRAME_H), "format": "RGB888"}))
    cam.start()
    time.sleep(1.5)  # Allow AE/AWB to settle

    failed = False
    try:
        with serial.Serial(port, args.baud, timeout=0.1) as ser:
            time.sleep(1.5)
            ser.reset_input_buffer()
            if read_telemetry(ser, timeout=2.0) is None:
                sys.exit("No 'S' telemetry from ESP32. Stop bombardeer.service first.")

            if args.zero:
                ser.write(b"H\n")
                ser.flush()
                time.sleep(0.5)

            ref_gray = capture_gray(cam)
            if float(ref_gray.std()) < 10.0:
                print("WARNING: Very low scene contrast; turn on IR light or test in daylight.")

            print(f"Baseline captured ({FRAME_W}x{FRAME_H}). Running {args.cycles} cycles (±{args.pan} mrad)...\n")

            for c in range(1, args.cycles + 1):
                for label, target_pan in (("RIGHT", -args.pan), ("LEFT ", +args.pan)):
                    dt_out, vp_out = move_and_wait(ser, target_pan, args.tilt)
                    time.sleep(0.25)
                    dt_back, vp_back = move_and_wait(ser, 0, 0)
                    time.sleep(0.40)  # Let mechanical vibration settle

                    cur_gray = capture_gray(cam)
                    dx, dy, corr = measure_shift_px(ref_gray, cur_gray)
                    pan_err_mrad = math.atan2(dx, FOCAL_LENGTH_PX) * 1000.0
                    tilt_err_mrad = math.atan2(dy, FOCAL_LENGTH_PX) * 1000.0
                    ok = (abs(dx) <= args.max_drift_px) and (abs(dy) <= args.max_drift_px) and (corr >= 0.65)
                    status = "PASS" if ok else "FAIL"
                    if not ok:
                        failed = True
                        diff_img = cv2.absdiff(ref_gray, cur_gray)
                        cv2.imwrite(f"pan_drift_fail_c{c}_{label.strip()}.jpg", diff_img)

                    print(
                        f"Cycle {c} {label} | out {dt_out:.2f}s ({vp_out:4.0f} mrad/s) "
                        f"back {dt_back:.2f}s ({vp_back:4.0f} mrad/s) | "
                        f"drift: pan={dx:+5.1f}px ({pan_err_mrad:+5.1f} mrad), "
                        f"tilt={dy:+5.1f}px ({tilt_err_mrad:+5.1f} mrad) | corr={corr:.2f} [{status}]"
                    )

            print("\nOVERALL RESULT:", "FAIL — mechanical slip or step loss detected" if failed else "PASS — zero measurable drift")
            sys.exit(1 if failed else 0)
    except KeyboardInterrupt:
        print("\nInterrupted — halting turret.")
    finally:
        cam.stop()


if __name__ == "__main__":
    main()