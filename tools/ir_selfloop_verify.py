#!/usr/bin/env python3
"""ESP self-loop IR verifier (KY-005 TX -> KY-022 RX on same ESP)."""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

import serial


EXPECTED = {
    "POWER_TOGGLE": "B2321DE2",
    "FAN_SPEED_STEP": "B2325DA2",
    "FAN_CYCLE_STEP": "B2329768",
}


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Verify ESP TX->RX self-loop IR codes.")
    p.add_argument("--port", default="/dev/cu.usbmodem101", help="ESP serial port")
    p.add_argument("--baud", type=int, default=115200, help="Serial baud")
    p.add_argument("--listen-ms", type=int, default=5000, help="Listen window per action")
    return p.parse_args()


def extract_irtx_packed(line: str) -> str | None:
    m = re.search(r"packed=0x([0-9A-Fa-f]+)", line)
    return m.group(1).upper() if m else None


def extract_irrx_packed(line: str) -> str | None:
    # Example: IRRX,NEC (Repeat),0xB2325DA2,32
    m = re.search(r"IRRX,[^,]*,0x([0-9A-Fa-f]+),", line)
    return m.group(1).upper() if m else None


def run_action(ser: serial.Serial, action: str, listen_ms: int) -> tuple[str | None, str | None, list[str]]:
    ser.reset_input_buffer()
    ser.write(f"CMD,{action}\n".encode("utf-8"))

    end = time.time() + (listen_ms / 1000.0)
    irtx = None
    irrx = None
    lines: list[str] = []

    while time.time() < end:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue
        lines.append(line)
        if line.startswith("IRTX,") and irtx is None:
            irtx = extract_irtx_packed(line)
        if line.startswith("IRRX,") and irrx is None:
            irrx = extract_irrx_packed(line)
        if irtx and irrx:
            break

    return irtx, irrx, lines


def main() -> int:
    args = parse_args()
    if not Path(args.port).exists():
        print(f"FAIL missing port: {args.port}")
        return 2

    overall_ok = True
    with serial.Serial(args.port, args.baud, timeout=0.2) as ser:
        time.sleep(0.7)
        for action, expected in EXPECTED.items():
            irtx, irrx, _ = run_action(ser, action, args.listen_ms)
            ok = (irtx == expected) and (irrx == expected)
            overall_ok = overall_ok and ok
            print(
                f"{'PASS' if ok else 'FAIL'} {action} "
                f"expected=0x{expected} irtx={('0x'+irtx) if irtx else 'NONE'} "
                f"irrx={('0x'+irrx) if irrx else 'NONE'}"
            )

    print(f"OVERALL_OK: {overall_ok}")
    return 0 if overall_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

