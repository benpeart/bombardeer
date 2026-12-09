#!/usr/bin/env python3
"""
ESP32 firmware flasher (Raspberry Pi or Windows/Linux dev machine).

Default mode: serial OTA. The running firmware's 'U' command receives the new
app image over the existing USB serial link, writes it to the idle OTA slot,
verifies the MD5 and reboots into it. No boot-mode buttons or extra wiring.
(The classic ESP32 ROM cannot be put into download mode from software, so a
wire-free esptool flash is not possible.)

Fallback (--esptool): classic esptool flash, for the one-time install of an
OTA-capable image or recovery. The board must already be in download mode
(hold BOOT/IO0, tap EN). otadata is erased so the freshly written slot boots.

Exit codes: 0 ok, 1 error, 3 flashed but new firmware did not answer 'Y'.
"""

import argparse
import glob
import hashlib
import os
import shutil
import subprocess
import sys
import time

try:
    import serial
except ImportError:
    serial = None

CHUNK = 1024


def resolve_port(explicit_port: str) -> str:
    if explicit_port:
        return explicit_port
    by_id = sorted(glob.glob("/dev/serial/by-id/*"))
    if by_id:
        return by_id[0]
    for candidate in ("/dev/ttyUSB0", "/dev/ttyACM0"):
        if os.path.exists(candidate):
            return candidate
    # Windows (and anything else pyserial can enumerate): prefer a CP210x/CH340/FTDI bridge
    if serial is not None:
        from serial.tools import list_ports

        ports = list(list_ports.comports())
        for p in ports:
            if p.vid in (0x10C4, 0x1A86, 0x0403):
                return p.device
        if len(ports) == 1:
            return ports[0].device
    raise FileNotFoundError("No serial port found; pass --port (e.g. /dev/ttyUSB0 or COM3).")


def open_port(port: str, baud: int, timeout: float = 0.5):
    if serial is None:
        raise RuntimeError("pyserial is not installed (apt install python3-serial / pip install pyserial).")
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = timeout
    ser.write_timeout = 5
    ser.dtr = False  # do not reset the ESP32 on open
    ser.rts = False
    ser.open()
    return ser


def read_u_line(ser, deadline: float) -> str:
    """Return the next 'U ...' protocol line, ignoring unrelated telemetry lines."""
    while time.time() < deadline:
        line = ser.readline().decode("ascii", errors="ignore").strip()
        if line.startswith("U "):
            return line
    raise TimeoutError("timed out waiting for a reply from the ESP32")


INTERACTIVE = sys.stdout.isatty()
BAR_WIDTH = 40


def show_progress(pct: int) -> None:
    """Redraw one progress bar line in place; on a non-terminal, log every 10% instead."""
    if INTERACTIVE:
        filled = BAR_WIDTH * pct // 100
        bar = "#" * filled + "-" * (BAR_WIDTH - filled)
        print(f"\r[FLASH] [{bar}] {pct:3d}%", end="", flush=True)
    elif pct % 10 == 0:
        print(f"[FLASH] {pct}%", flush=True)


def ota_flash(port: str, baud: int, image: bytes) -> None:
    md5 = hashlib.md5(image).hexdigest()
    ser = open_port(port, baud)
    try:
        time.sleep(0.1)
        ser.reset_input_buffer()
        print(f"[FLASH] Starting serial OTA: {len(image)} bytes, md5 {md5}")
        ser.write(f"U {len(image)} {md5}\n".encode("ascii"))
        ser.flush()
        reply = read_u_line(ser, time.time() + 5)
        if reply != "U READY":
            raise RuntimeError(f"ESP32 refused update: {reply}")

        sent = 0
        last_pct = -1
        while sent < len(image):
            block = image[sent : sent + CHUNK]
            ser.write(block)
            ser.flush()
            sent += len(block)
            reply = read_u_line(ser, time.time() + 10)
            if not reply.startswith("U ACK"):
                raise RuntimeError(f"ESP32 aborted update: {reply}")
            pct = sent * 100 // len(image)
            if pct != last_pct:
                show_progress(pct)
                last_pct = pct
        if INTERACTIVE:
            print()  # finish the progress line

        reply = read_u_line(ser, time.time() + 15)
        if reply != "U OK":
            raise RuntimeError(f"ESP32 rejected image: {reply}")
        print("[FLASH] Image accepted and verified; ESP32 rebooting into new firmware.")
    finally:
        ser.close()


def esptool_flash(port: str, baud: int, chip: str, address: str, bin_path: str) -> int:
    if subprocess.run([sys.executable, "-c", "import esptool"], capture_output=True).returncode == 0:
        base = [sys.executable, "-m", "esptool"]
    elif shutil.which("esptool.py"):
        base = ["esptool.py"]
    elif shutil.which("esptool"):
        base = ["esptool"]
    else:
        print("ERROR: esptool not found (pip install esptool).", file=sys.stderr)
        return 1

    common = base + ["--chip", chip, "--port", port, "--baud", str(baud), "--before", "no_reset"]
    # Reset the OTA selector so the bootloader runs the app we just wrote at the factory offset.
    for cmd in (
        common + ["--after", "no_reset", "erase_region", "0xe000", "0x2000"],
        common + ["--after", "hard_reset", "write_flash", address, bin_path],
    ):
        print("[FLASH] Running:", " ".join(cmd))
        rc = subprocess.run(cmd).returncode
        if rc != 0:
            print(f"ERROR: esptool exited with code {rc}", file=sys.stderr)
            return rc
    return 0


def verify_firmware(port: str, baud: int, timeout: float = 15.0) -> bool:
    """Confirm the new app is running using the 'Y' timestamp echo."""
    deadline = time.time() + timeout
    time.sleep(1.0)  # let the reboot start
    ser = open_port(port, baud, timeout=0.3)
    try:
        while time.time() < deadline:
            ser.reset_input_buffer()
            ser.write(b"Y 12345\n")
            ser.flush()
            end = time.time() + 0.6
            while time.time() < end:
                line = ser.readline().decode("ascii", errors="ignore").strip()
                if line.startswith("Y 12345 "):
                    return True
    finally:
        ser.close()
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description="Flash an ESP32 .bin app image over serial.")
    parser.add_argument("firmware_bin", help="Path to compiled firmware.bin")
    parser.add_argument("--port", default="", help="Serial port (default: auto-detect)")
    parser.add_argument("--baud", type=int, default=921600, help="Serial baud rate (default: 921600)")
    parser.add_argument("--esptool", action="store_true", help="Use esptool (board must be in download mode) instead of serial OTA")
    parser.add_argument("--chip", default="esp32", help="Chip for esptool (default: esp32)")
    parser.add_argument("--address", default="0x10000", help="esptool flash offset (default: 0x10000)")
    parser.add_argument("--verify", action="store_true", help="After flashing, confirm the new firmware answers 'Y'")
    args = parser.parse_args()

    bin_path = os.path.abspath(args.firmware_bin)
    if not os.path.isfile(bin_path):
        print(f"ERROR: Firmware file not found: {bin_path}", file=sys.stderr)
        return 1

    try:
        port = resolve_port(args.port)
    except FileNotFoundError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    print(f"[FLASH] Target port: {port} | Image: {bin_path} | Mode: {'esptool' if args.esptool else 'serial OTA'}")

    if args.esptool:
        rc = esptool_flash(port, args.baud, args.chip, args.address, bin_path)
        if rc != 0:
            return rc
    else:
        with open(bin_path, "rb") as f:
            image = f.read()
        try:
            ota_flash(port, args.baud, image)
        except Exception as exc:
            print(f"ERROR: OTA failed: {exc}", file=sys.stderr)
            return 1

    print("[FLASH] Flash step complete.")
    if args.verify:
        print("[FLASH] Verifying new firmware responds on serial...")
        if not verify_firmware(port, args.baud):
            print("ERROR: Flash finished but firmware did not answer 'Y'.", file=sys.stderr)
            return 3
        print("[FLASH] Verified: firmware is running and responding.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
