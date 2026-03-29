#!/usr/bin/env python3
"""Pull an IR file from Flipper Zero CLI storage over USB serial."""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

import serial


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Pull Flipper IR file via serial CLI.")
    p.add_argument("--port", required=True, help="Flipper serial port, e.g. /dev/cu.usbmodemflip_Avalat1")
    p.add_argument("--source", required=True, help="Flipper path, e.g. /ext/infrared/Remote.ir")
    p.add_argument("--out", required=True, type=Path, help="Local output path")
    return p.parse_args()


def strip_ansi(s: str) -> str:
    return re.sub(r"\x1b\[[0-9;]*m", "", s)


def pull_file(port: str, source: str) -> str:
    cmd = f"storage read {source}\r\n"
    ser = serial.Serial(port, 115200, timeout=0.2)
    try:
        # Drain banner/prompt.
        start = time.time()
        while time.time() - start < 1.0:
            ser.read(ser.in_waiting or 1)

        ser.write(cmd.encode("utf-8"))
        out = []
        start = time.time()
        while time.time() - start < 8.0:
            b = ser.read(ser.in_waiting or 1)
            if b:
                out.append(b)
        text = strip_ansi((b"".join(out)).decode("utf-8", errors="replace"))
    finally:
        ser.close()

    lines = text.splitlines()
    content: list[str] = []
    capture = False
    for ln in lines:
        if f"storage read {source}" in ln:
            capture = True
            continue
        if capture and ln.strip().startswith(">:"):
            break
        if capture:
            content.append(ln)

    # Flipper prepends "Size: NNN"; remove it if present.
    if content and content[0].strip().lower().startswith("size:"):
        content = content[1:]

    return "\n".join(content).strip() + "\n"


def main() -> int:
    args = parse_args()
    data = pull_file(args.port, args.source)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(data, encoding="utf-8")
    print(f"Wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
