#!/usr/bin/env python3
"""Log overnight temperature lines from ESP32 serial output to CSV.

Expected device line format:
  LOG,<sample_count>,<ms_since_boot>,<temp_c>
  ERR,<sample_count>,<ms_since_boot>,SENSOR_DISCONNECTED
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import sys
from pathlib import Path

import serial


def default_output_path() -> Path:
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    return Path.cwd() / f"water_temp_{stamp}.csv"


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Log ESP32 water temperature to CSV.")
    p.add_argument("--port", required=True, help="Serial port, e.g. /dev/tty.usbmodemXXXX")
    p.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    p.add_argument("--output", type=Path, default=default_output_path(), help="CSV output path")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)

    with serial.Serial(args.port, args.baud, timeout=2) as ser, args.output.open(
        "w", newline="", encoding="utf-8"
    ) as f:
        writer = csv.writer(f)
        writer.writerow(["host_timestamp_iso", "record_type", "sample_count", "ms_since_boot", "temp_c_or_error"])
        print(f"Logging from {args.port} -> {args.output}")
        print("Press Ctrl+C to stop.")

        while True:
            raw = ser.readline()
            if not raw:
                continue

            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            host_ts = dt.datetime.now().isoformat(timespec="seconds")

            # Pass through comments for visibility, but don't write them.
            if line.startswith("#"):
                print(line)
                continue

            parts = line.split(",", 3)
            if len(parts) != 4 or parts[0] not in {"LOG", "ERR"}:
                print(f"[IGNORED] {line}")
                continue

            writer.writerow([host_ts, parts[0], parts[1], parts[2], parts[3]])
            f.flush()
            print(f"[{host_ts}] {line}")


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nStopped.")
        raise SystemExit(0)
