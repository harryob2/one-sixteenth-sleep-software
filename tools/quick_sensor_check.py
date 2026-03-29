#!/usr/bin/env python3
"""Fast YES/NO DS18B20 health check over ESP32 serial output.

Usage:
  python3 tools/quick_sensor_check.py
  python3 tools/quick_sensor_check.py --port /dev/cu.usbmodem101

Exit codes:
  0 = YES (sensor reading seen)
  1 = NO (sensor error seen or no valid reading in time)
"""

from __future__ import annotations

import argparse
import json
import subprocess
import time
from pathlib import Path

try:
    import serial  # type: ignore
except Exception as exc:  # pragma: no cover
    print(f"NO pyserial import failed: {exc}")
    raise SystemExit(1)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Fast YES/NO sensor check.")
    p.add_argument("--port", help="Serial port (auto-detected if omitted).")
    p.add_argument("--baud", type=int, default=115200, help="Baud rate (default 115200).")
    p.add_argument("--timeout", type=float, default=8.0, help="Seconds to wait for verdict (default 8).")
    return p.parse_args()


def find_esp32_port() -> str | None:
    try:
        proc = subprocess.run(
            ["arduino-cli", "board", "list", "--format", "json"],
            check=True,
            capture_output=True,
            text=True,
            timeout=5,
        )
        data = json.loads(proc.stdout)
        ports = data.get("detected_ports", [])
    except Exception:
        ports = []

    for item in ports:
        port = item.get("port", {})
        addr = port.get("address", "")
        boards = item.get("matching_boards", [])
        if any("esp32" in (b.get("fqbn", "").lower()) for b in boards):
            return addr
        props = port.get("properties", {})
        if str(props.get("vid", "")).lower() == "0x303a":
            return addr

    # Fallback to common macOS USB serial naming.
    candidates = sorted(Path("/dev").glob("cu.usbmodem*"))
    if candidates:
        return str(candidates[0])
    candidates = sorted(Path("/dev").glob("tty.usbmodem*"))
    if candidates:
        return str(candidates[0])
    return None


def pulse_reset(ser: serial.Serial) -> None:
    """Try to force a quick reboot so firmware emits startup lines immediately."""
    try:
        ser.dtr = False
        ser.rts = True
        time.sleep(0.05)
        ser.rts = False
        time.sleep(0.12)
        ser.rts = True
        ser.dtr = False
        time.sleep(0.10)
        ser.reset_input_buffer()
    except Exception:
        # If control lines are unsupported, just continue with passive read.
        pass


def classify_line(line: str) -> str | None:
    up = line.upper()
    if line.startswith("LOG,"):
        return "YES"
    if "ROM=28:" in up or "FAMILY=0X28" in up:
        return "YES"
    if "SENSOR_NOT_FOUND" in up or "SENSOR_DISCONNECTED" in up:
        return "NO"
    return None


def _read_until_deadline(ser: serial.Serial, deadline: float) -> tuple[str, str] | None:
    last_line = ""
    while time.time() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue
        last_line = line
        verdict = classify_line(line)
        if verdict:
            return verdict, line
    if last_line:
        return "NO", f"timed out; last_line={last_line}"
    return "NO", "timed out; no serial data"


def run_check(port: str, baud: int, timeout_s: float) -> tuple[str, str]:
    deadline = time.time() + timeout_s
    last_error = ""

    # Retry open/read across short macOS port re-enumeration windows.
    for _ in range(4):
        if time.time() >= deadline:
            break
        try:
            with serial.Serial(port=port, baudrate=baud, timeout=0.25) as ser:
                pulse_reset(ser)
                result = _read_until_deadline(ser, deadline)
                if result:
                    return result
        except Exception as exc:
            last_error = str(exc)
            time.sleep(0.35)

            # Port name may change after USB reset; re-detect.
            detected = find_esp32_port()
            if detected:
                port = detected

    if last_error:
        return "NO", f"serial error after retries: {last_error}"
    return "NO", "timed out; no serial data"


def main() -> int:
    args = parse_args()
    port = args.port or find_esp32_port()
    if not port:
        print("NO no ESP32 serial port found")
        return 1

    try:
        verdict, detail = run_check(port=port, baud=args.baud, timeout_s=args.timeout)
    except Exception as exc:
        print(f"NO serial error on {port}: {exc}")
        return 1

    print(f"{verdict} port={port} detail={detail}")
    return 0 if verdict == "YES" else 1


if __name__ == "__main__":
    raise SystemExit(main())
