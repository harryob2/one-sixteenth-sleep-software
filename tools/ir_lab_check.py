#!/usr/bin/env python3
"""Hardware-in-loop IR lab checker for ESP32-C3 + Flipper Zero.

Runs two directional checks:
1) ESP TX -> Flipper RX decode (protocol-level correctness).
2) Flipper TX -> ESP RX pin activity (raw edge-level sanity).

This script is designed to give immediate, actionable diagnostics for wiring/signal issues.
"""

from __future__ import annotations

import argparse
import re
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import serial


EXPECTED_ADDR = "4C4D"
EXPECTED_CMD_SET = {"47B8", "45BA", "16E9"}


@dataclass
class EspToFlipperResult:
    ok: bool
    seen_pairs: set[tuple[str, str]]
    detail: str


@dataclass
class FlipperToEspProbeResult:
    ok: bool
    edges: int
    low_samples: int
    high_samples: int
    first_level: int
    last_level: int
    detail: str


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="IR lab check for One Sixteenth Sleep hardware loop.")
    p.add_argument("--esp-port", default="/dev/cu.usbmodem101", help="ESP serial port")
    p.add_argument(
        "--flipper-port",
        default="/dev/cu.usbmodemflip_Avalat1",
        help="Flipper serial port",
    )
    p.add_argument("--baud", type=int, default=115200, help="Serial baud for both devices")
    p.add_argument(
        "--probe-ms",
        type=int,
        default=1800,
        help="ESP raw RX probe duration in milliseconds",
    )
    p.add_argument(
        "--spam-interval-ms",
        type=int,
        default=55,
        help="Interval between Flipper tx commands during probe",
    )
    return p.parse_args()


def strip_ansi(s: str) -> str:
    return re.sub(r"\x1b\[[0-9;]*m", "", s)


def read_for(ser: serial.Serial, seconds: float) -> str:
    end = time.time() + seconds
    out = []
    while time.time() < end:
        b = ser.read(ser.in_waiting or 1)
        if b:
            out.append(b)
    return strip_ansi((b"".join(out)).decode("utf-8", errors="replace"))


def write_cmd(ser: serial.Serial, cmd: str, wait_s: float = 0.35) -> str:
    ser.write((cmd + "\r\n").encode("utf-8"))
    return read_for(ser, wait_s)


def parse_nec_pairs(text: str) -> set[tuple[str, str]]:
    pairs: set[tuple[str, str]] = set()
    for line in text.splitlines():
        m = re.search(r"NECext,\s*A:0x([0-9A-Fa-f]+),\s*C:0x([0-9A-Fa-f]+)", line)
        if not m:
            continue
        pairs.add((m.group(1).upper(), m.group(2).upper()))
    return pairs


def run_esp_to_flipper(flp: serial.Serial, esp: serial.Serial) -> EspToFlipperResult:
    _ = write_cmd(flp, "loader close", wait_s=0.4)
    flp.reset_input_buffer()
    flp.write(b"ir rx\r\n")
    _ = read_for(flp, 0.35)

    # Trigger all 3 ESP-side commands.
    for cmd in ("CMD,POWER_TOGGLE\n", "CMD,FAN_SPEED_STEP\n", "CMD,FAN_CYCLE_STEP\n"):
        esp.write(cmd.encode("utf-8"))
        time.sleep(2.2)

    rx_text = read_for(flp, 0.8)
    flp.write(b"\x03")
    rx_text += read_for(flp, 0.25)

    pairs = parse_nec_pairs(rx_text)
    matched_cmds = {cmd for addr, cmd in pairs if addr == EXPECTED_ADDR and cmd in EXPECTED_CMD_SET}
    ok = len(matched_cmds) == 3
    if ok:
        detail = "Flipper decoded all expected ESP commands"
    else:
        detail = f"Missing decoded commands: {sorted(EXPECTED_CMD_SET - matched_cmds)}; seen={sorted(pairs)}"
    return EspToFlipperResult(ok=ok, seen_pairs=pairs, detail=detail)


def parse_irprobe_line(line: str) -> dict[str, int] | None:
    if not line.startswith("IRPROBE,"):
        return None
    fields = {
        "edges": 0,
        "low": 0,
        "high": 0,
        "first": 0,
        "last": 0,
    }
    for key in fields:
        m = re.search(rf"{key}=(\d+)", line)
        if not m:
            return None
        fields[key] = int(m.group(1))
    return fields


def run_flipper_to_esp_probe(
    flp: serial.Serial,
    esp: serial.Serial,
    probe_ms: int,
    spam_interval_ms: int,
) -> FlipperToEspProbeResult:
    _ = write_cmd(flp, "loader close", wait_s=0.4)
    flp.reset_input_buffer()
    esp.reset_input_buffer()

    stop = threading.Event()

    def spam_tx() -> None:
        seq = [
            "ir tx NECext 4C4D 47B8",
            "ir tx NECext 4C4D 45BA",
            "ir tx NECext 4C4D 16E9",
        ]
        i = 0
        while not stop.is_set():
            flp.write((seq[i % len(seq)] + "\r\n").encode("utf-8"))
            i += 1
            time.sleep(spam_interval_ms / 1000.0)
            _ = read_for(flp, 0.02)

    thread = threading.Thread(target=spam_tx, daemon=True)
    thread.start()
    time.sleep(0.12)

    esp.write(f"CMD,IRRX_PROBE,{probe_ms}\n".encode("utf-8"))
    deadline = time.time() + (probe_ms / 1000.0) + 2.0
    probe_line = None
    while time.time() < deadline:
        line = esp.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        if line.startswith("IRPROBE,"):
            probe_line = line
            break

    stop.set()
    thread.join(timeout=0.5)

    if not probe_line:
        return FlipperToEspProbeResult(
            ok=False,
            edges=0,
            low_samples=0,
            high_samples=0,
            first_level=0,
            last_level=0,
            detail="No IRPROBE line from ESP (firmware missing IRRX_PROBE or serial issue)",
        )

    parsed = parse_irprobe_line(probe_line)
    if not parsed:
        return FlipperToEspProbeResult(
            ok=False,
            edges=0,
            low_samples=0,
            high_samples=0,
            first_level=0,
            last_level=0,
            detail=f"Malformed IRPROBE line: {probe_line}",
        )

    edges = parsed["edges"]
    low = parsed["low"]
    high = parsed["high"]
    first = parsed["first"]
    last = parsed["last"]

    if edges > 20 and low > 0 and high > 0:
        return FlipperToEspProbeResult(
            ok=True,
            edges=edges,
            low_samples=low,
            high_samples=high,
            first_level=first,
            last_level=last,
            detail=f"ESP RX pin sees IR activity (edges={edges})",
        )

    # Useful hardware diagnosis hints.
    if edges == 0 and low > 0 and high == 0:
        detail = (
            "ESP RX pin is stuck LOW (likely OUT/GND swapped, wrong receiver pinout/orientation, or bad receiver module)"
        )
    elif edges == 0 and high > 0 and low == 0:
        detail = (
            "ESP RX pin is stuck HIGH (no IR seen; likely no signal path, wrong data pin, or no power to receiver)"
        )
    else:
        detail = f"Too few edges on ESP RX pin (edges={edges}, low={low}, high={high})"

    return FlipperToEspProbeResult(
        ok=False,
        edges=edges,
        low_samples=low,
        high_samples=high,
        first_level=first,
        last_level=last,
        detail=detail,
    )


def main() -> int:
    args = parse_args()

    if not Path(args.esp_port).exists():
        print(f"FAIL: ESP port missing: {args.esp_port}")
        return 2
    if not Path(args.flipper_port).exists():
        print(f"FAIL: Flipper port missing: {args.flipper_port}")
        return 2

    print(f"ESP port: {args.esp_port}")
    print(f"Flipper port: {args.flipper_port}")

    try:
        esp = serial.Serial(args.esp_port, args.baud, timeout=0.1)
        flp = serial.Serial(args.flipper_port, args.baud, timeout=0.1)
    except Exception as exc:
        print(f"FAIL: serial open error: {exc}")
        return 2

    with esp, flp:
        time.sleep(0.35)
        esp.reset_input_buffer()
        flp.reset_input_buffer()

        esp_to_flipper = run_esp_to_flipper(flp, esp)
        flipper_to_esp = run_flipper_to_esp_probe(
            flp,
            esp,
            probe_ms=args.probe_ms,
            spam_interval_ms=args.spam_interval_ms,
        )

    print("")
    print("[ESP -> Flipper]")
    print(f"OK: {esp_to_flipper.ok}")
    print(f"Detail: {esp_to_flipper.detail}")
    if esp_to_flipper.seen_pairs:
        print(f"Seen: {sorted(esp_to_flipper.seen_pairs)}")

    print("")
    print("[Flipper -> ESP]")
    print(f"OK: {flipper_to_esp.ok}")
    print(f"Detail: {flipper_to_esp.detail}")
    print(
        "Probe: "
        f"edges={flipper_to_esp.edges} "
        f"low={flipper_to_esp.low_samples} "
        f"high={flipper_to_esp.high_samples} "
        f"first={flipper_to_esp.first_level} "
        f"last={flipper_to_esp.last_level}"
    )

    overall_ok = esp_to_flipper.ok and flipper_to_esp.ok
    print("")
    print(f"OVERALL_OK: {overall_ok}")
    return 0 if overall_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

