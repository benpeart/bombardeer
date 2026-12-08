#!/usr/bin/env python3
"""Round-trip pan slew repeatability & drift test for Bombardeer ESP32 firmware."""

import argparse
import os
import sys
import time
import serial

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
    sys.exit("No ESP32 serial port found. Pass --port explicitly (e.g. --port /dev/ttyUSB0 or COM5).")


def read_telemetry(ser: serial.Serial, timeout: float = 0.2):
    """Reads lines until a valid 'S <ms> <pan> <tilt> <fire> <moving>' packet arrives."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        parts = raw.decode("ascii", errors="ignore").strip().split()
        if len(parts) == 6 and parts[0] == "S":
            try:
                return int(parts[1]), int(parts[2]), int(parts[3]), int(parts[4]), int(parts[5])
            except ValueError:
                continue
    return None


def move_and_wait(ser: serial.Serial, pan: int, tilt: int, timeout: float = 8.0):
    ser.write(f"P {pan} {tilt}\n".encode("ascii"))
    ser.flush()

    t_start = time.monotonic()
    saw_motion = False
    prev_t = None
    prev_pan = None
    peak_v_pan = 0.0
    last_tel = None

    while time.monotonic() - t_start < timeout:
        tel = read_telemetry(ser, timeout=0.15)
        if tel is None:
            continue
        now = time.monotonic()
        _, cur_pan, cur_tilt, _, moving = tel
        last_tel = tel

        if moving:
            saw_motion = True
        if prev_t is not None and (now - prev_t) > 0.02:
            v = abs(cur_pan - prev_pan) / (now - prev_t)
            peak_v_pan = max(peak_v_pan, v)
        prev_t, prev_pan = now, cur_pan

        at_target = abs(cur_pan - pan) <= 3 and abs(cur_tilt - tilt) <= 3
        if at_target and not moving and (saw_motion or (now - t_start) > 0.25):
            return time.monotonic() - t_start, peak_v_pan, cur_pan, cur_tilt

    raise TimeoutError(f"Timed out waiting for P({pan}, {tilt}); last telemetry={last_tel}")


def main():
    ap = argparse.ArgumentParser(description="Bombardeer round-trip pan slew repeatability test")
    ap.add_argument("--port", default=None, help="Serial port (auto-detects on Pi if omitted)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--pan", type=int, default=750, help="Slew amplitude in mrad (default: 750)")
    ap.add_argument("--tilt", type=int, default=0, help="Tilt during outer stop in mrad (default: 0)")
    ap.add_argument("--cycles", type=int, default=3, help="Number of bidirectional round-trip cycles")
    ap.add_argument("--dwell", type=float, default=1.5, help="Pause (s) at home to inspect alignment")
    ap.add_argument("--zero", action="store_true", help="Send 'H' to zero coordinates before starting")
    args = ap.parse_args()

    port = find_port(args.port)
    print(f"Connecting to {port} @ {args.baud} baud...")

    with serial.Serial(port, args.baud, timeout=0.1) as ser:
        time.sleep(1.5)  # Allow ESP32 boot/USB-UART settle
        ser.reset_input_buffer()

        tel = read_telemetry(ser, timeout=2.0)
        if tel is None:
            sys.exit("No 'S' telemetry received from ESP32. Is the bombardeer service still running?")
        print(f"Connected | Initial pose: Pan={tel[1]:+d} mrad, Tilt={tel[2]:+d} mrad")

        try:
            if args.zero:
                ser.write(b"H\n")
                ser.flush()
                time.sleep(0.5)
                print("Zeroed home coordinates via 'H'.")

            waypoints = [
                (-args.pan, args.tilt),
                (0, 0),
                (+args.pan, args.tilt),
                (0, 0),
            ]

            for c in range(1, args.cycles + 1):
                print(f"\n--- Cycle {c}/{args.cycles} ---")
                for wp_pan, wp_tilt in waypoints:
                    dt, peak_v, end_p, end_t = move_and_wait(ser, wp_pan, wp_tilt)
                    print(
                        f"  P({wp_pan:+5d}, {wp_tilt:+4d}) -> arrived ({end_p:+5d}, {end_t:+4d}) "
                        f"in {dt:.2f}s | peak pan {peak_v:6.0f} mrad/s"
                    )
                    time.sleep(args.dwell if (wp_pan == 0 and wp_tilt == 0) else 0.4)

            print("\nDone. Verify physical alignment mark / landmark returned to exact home.")
        except KeyboardInterrupt:
            print("\nInterrupted — sending emergency halt ('X').")
            ser.write(b"X\n")
            ser.flush()


if __name__ == "__main__":
    main()