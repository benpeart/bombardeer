# flash_esp32.py

Flashes a compiled ESP32 app image (`firmware.bin`) to the ESP32 over its USB serial link. Runs on the Raspberry Pi or on a Windows/Linux dev machine.

## How it works

The classic ESP32 cannot be put into ROM download mode from software, and this board's DTR line is not wired to IO0, so esptool cannot auto-flash it. Instead the script uses **serial OTA**:

1. It sends `U <size> <md5>` to the running firmware.
2. The firmware stops the steppers and solenoid, opens the idle OTA slot and replies `U READY`.
3. The script streams the image in 1 KB chunks. The firmware acknowledges each chunk (`U ACK <bytes>`).
4. The firmware checks the MD5, replies `U OK` and reboots into the new image.

If the transfer fails or is interrupted, or the MD5 doesn't match, the current firmware keeps running. Nothing is activated.

## Requirements

- Python 3 and `pyserial` (on the Pi: `sudo apt install python3-serial`).
- The ESP32 must already run OTA-capable firmware (see [First install](#first-install-and-recovery)).
- Nothing else may have the serial port open. On the Pi, stop the service first: `sudo systemctl stop bombardeer.service`.
- Xbox manual-override mode must be off. The firmware ignores serial input while it is active, so the flash would time out.

`esptool` is only needed for the `--esptool` fallback.

## Usage

```
python3 flash_esp32.py firmware.bin [options]
```

| Option | Default | Meaning |
|---|---|---|
| `--port` | auto-detect | Serial port, e.g. `/dev/ttyUSB0` or `COM3`. Auto-detect tries `/dev/serial/by-id/*`, `/dev/ttyUSB0`, `/dev/ttyACM0`, then a CP210x/CH340/FTDI port via pyserial. |
| `--baud` | `921600` | Serial baud rate. Must match the firmware. |
| `--verify` | off | After flashing, send `Y` pings until the new firmware answers, to confirm it booted. |
| `--esptool` | off | Use esptool instead of serial OTA. The board must be in download mode. |
| `--chip` | `esp32` | Chip passed to esptool. |
| `--address` | `0x10000` | esptool flash offset for the app image. |

Exit codes: `0` success, `1` error, `3` flashed but the new firmware did not answer `Y` (esptool's own error codes are passed through in `--esptool` mode).

## Typical workflows

### On the Windows dev machine (board plugged into the PC)

Build, then flash with the Python that PlatformIO installs (it already has pyserial and esptool):

```powershell
pio run -e release
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" rpi\tools\flash_esp32.py .pio\build\release\firmware.bin --verify
```

Add `--port COM3` to choose the port explicitly. Close any serial monitor first (it holds the COM port).

### To the ESP32 attached to the Raspberry Pi, from the dev machine

```powershell
scp rpi\tools\flash_esp32.py ben@bombardeer:~/bombardeer/tools/
scp .pio\build\release\firmware.bin ben@bombardeer:~/bombardeer/
ssh ben@bombardeer "sudo systemctl stop bombardeer.service; python3 ~/bombardeer/tools/flash_esp32.py ~/bombardeer/firmware.bin --verify; rc=`$?; sudo systemctl start bombardeer.service; exit `$rc"
```

The service is restarted even if the flash fails, and the ssh command returns the flash exit code.

### Directly on the Pi

```bash
sudo systemctl stop bombardeer.service
python3 ~/bombardeer/tools/flash_esp32.py ~/bombardeer/firmware.bin --verify
sudo systemctl start bombardeer.service
```

## First install and recovery

Serial OTA only works if the board already runs firmware that has the `U` command. Use the esptool fallback when:

- the board has never had this firmware (first install),
- the board still runs old firmware without OTA, or
- the running firmware is broken and no longer answers `U`.

1. Put the board in download mode: hold **BOOT** (IO0), tap **EN**, then release BOOT.
2. Flash with esptool:
   - `python3 flash_esp32.py firmware.bin --esptool` (on Windows, use the PlatformIO Python shown above)
3. The script erases `otadata` (`0xe000`, 8 KB) first, so the bootloader runs the image just written at `0x10000` and not a stale OTA slot, then flashes at `0x10000` and resets the board.

The board is only in download mode until the next reset. After this one-time step, all later flashes are hands-free.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `ERROR: OTA failed: timed out waiting for a reply` | Firmware doesn't have `U`, wrong port or baud, the port is held by another program, or manual-override mode is active. |
| `ESP32 refused update: U ERR begin ...` | Image larger than the OTA slot (1.25 MB with the default partition table), or flash error. |
| `ESP32 rejected image: U ERR end ...` | MD5 mismatch (corrupted transfer). Retry. The old firmware is still running. |
| `U ERR timeout` | The transfer stalled for more than 5 seconds. Retry. |
| Exit code 3 | Image was accepted, but the new firmware didn't answer `Y` within 15 s. Check the board with a serial monitor. |
| esptool: `Wrong boot mode detected (0x13)` | Board is not in download mode. Hold BOOT, tap EN and retry. Auto-reset can't do this on this board. |
| No serial port found | Pass `--port`. On the Pi, check `ls /dev/serial/by-id`. |
