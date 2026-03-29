#!/usr/bin/env python3
"""Quick health check for ESP IR receiver data pin using IRRX_PROBE."""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

import serial


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Check ESP IR RX pin electrical health.")
    p.add_argument("--port", default="/dev/cu.usbmodem101", help="ESP serial port")
    p.add_argument("--baud", type=int, default=115200, help="Serial baud")
    p.add_argument("--probe-ms", type=int, default=1000, help="Probe window in ms")
    return p.parse_args()


def parse_probe(line: str) -> tuple[int, int, int] | None:
    if not line.startswith("IRPROBE,"):
        return None
    m_edges = re.search(r"edges=(\d+)", line)
    m_low = re.search(r"low=(\d+)", line)
    m_high = re.search(r"high=(\d+)", line)
    if not (m_edges and m_low and m_high):
        return None
    return int(m_edges.group(1)), int(m_low.group(1)), int(m_high.group(1))


def main() -> int:
    args = parse_args()
    if not Path(args.port).exists():
        print(f"FAIL port missing: {args.port}")
        return 2

    with serial.Serial(args.port, args.baud, timeout=0.2) as ser:
        time.sleep(0.6)
        ser.reset_input_buffer()
        ser.write(f"CMD,IRRX_PROBE,{args.probe_ms}\n".encode("utf-8"))

        deadline = time.time() + (args.probe_ms / 1000.0) + 2.0
        probe_line = None
        while time.time() < deadline:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.startswith("IRPROBE,"):
                probe_line = line
                break

    if not probe_line:
        print("FAIL no IRPROBE line (firmware/serial mismatch)")
        return 2

    parsed = parse_probe(probe_line)
    if not parsed:
        print(f"FAIL malformed IRPROBE: {probe_line}")
        return 2

    edges, low, high = parsed
    print(probe_line)

    if edges > 0 and low > 0 and high > 0:
        print("PASS RX pin sees level transitions")
        return 0

    if edges == 0 and low > 0 and high == 0:
        print("FAIL RX pin stuck LOW (wiring short/pinout error/module fault)")
        return 1

    if edges == 0 and high > 0 and low == 0:
        print("FAIL RX pin stuck HIGH (no signal path/power/data mismatch)")
        return 1

    print("FAIL RX pin unstable but no meaningful transitions")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())

