#!/usr/bin/env python3
"""Convert Flipper IR raw entries into Arduino uint16_t arrays.

Usage:
  python3 flipper_ir_to_arduino.py /path/to/remote.ir
"""

from __future__ import annotations

import re
import sys
from pathlib import Path


def sanitize(name: str) -> str:
    out = re.sub(r"[^a-zA-Z0-9]+", "_", name.strip()).strip("_")
    if not out:
        out = "button"
    return out.lower()


def parse_flipper_ir(text: str):
    blocks = []
    current_name = None
    current_type = None

    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue

        if line.startswith("name:"):
            current_name = line.split(":", 1)[1].strip()
            continue

        if line.startswith("type:"):
            current_type = line.split(":", 1)[1].strip().lower()
            continue

        if line.startswith("data:"):
            data = line.split(":", 1)[1].strip()
            blocks.append((current_name or "button", current_type or "unknown", data))

    return blocks


def main() -> int:
    if len(sys.argv) != 2:
        print("Usage: python3 flipper_ir_to_arduino.py /path/to/remote.ir", file=sys.stderr)
        return 2

    path = Path(sys.argv[1])
    if not path.exists():
        print(f"File not found: {path}", file=sys.stderr)
        return 2

    text = path.read_text(encoding="utf-8", errors="replace")
    blocks = parse_flipper_ir(text)

    if not blocks:
        print("No IR data blocks found.", file=sys.stderr)
        return 1

    print("// Generated from Flipper IR file")
    print("// Paste arrays into one_sixteenth_sleep_controller.ino")
    print()

    for name, typ, data in blocks:
        safe_name = sanitize(name)
        if typ != "raw":
            print(f"// {safe_name}: non-raw entry detected (type={typ})")
            print("// Convert this button to raw in Flipper for easiest Arduino replay.")
            print()
            continue

        nums = [n for n in data.split() if re.fullmatch(r"-?\d+", n)]
        if not nums:
            print(f"// {safe_name}: raw entry had no numeric timings")
            print()
            continue

        abs_nums = [str(abs(int(n))) for n in nums]
        print(f"const uint16_t RAW_{safe_name.upper()}[] = {{")
        print("  " + ", ".join(abs_nums))
        print("};")
        print(f"const size_t RAW_{safe_name.upper()}_LEN = sizeof(RAW_{safe_name.upper()}) / sizeof(uint16_t);")
        print()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
