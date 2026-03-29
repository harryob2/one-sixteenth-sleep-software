#!/usr/bin/env python3
"""IR power-command comparison matrix for ESP32-C3 + Flipper Zero.

What it checks:
1) ESP KY-005 transmit path by sending CMD,POWER_TOGGLE and reading ESP IRRX decode.
2) Flipper transmit attempts (multiple CLI forms) captured on ESP KY-022 via IRRX_PROBE.
3) Optional Flipper-side capture attempt (ESP TX -> Flipper `ir rx`) to detect CLI command-channel health.

This script is intentionally defensive: short writes, bounded timeouts, and per-test reconnects.
"""

from __future__ import annotations

import argparse
import re
import time
from dataclasses import dataclass
from pathlib import Path

import serial


EXPECTED_PACKED_POWER = "B2321DE2"

FLIPPER_TX_METHODS = [
    ("cli_parsed_normal", "ir tx NECext 4C4D 47B8"),
    ("cli_parsed_0x", "ir tx NECext 0x4C4D 0x47B8"),
    ("cli_parsed_reversed", "ir tx NECext 4D4C B847"),
    (
        "cli_raw_wave",
        "ir tx RAW F:38000 DC:33 9000 4500 560 560 560 1690 560 560 560 1690 560",
    ),
]


@dataclass
class EspBaselineResult:
    ok: bool
    packed: str | None
    detail: str


@dataclass
class FlipperToEspResult:
    method: str
    command: str
    edges: int
    low_samples: int
    high_samples: int
    decoded_irrx: str | None
    write_error: str | None


@dataclass
class EspToFlipperCliRxResult:
    ok: bool
    detail: str


IRPROBE_RE = re.compile(r"edges=(\d+),low=(\d+),high=(\d+)")
IRRX_PACKED_RE = re.compile(r"IRRX,[^,]*,0x([0-9A-Fa-f]+),")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Compare ESP and Flipper power-command transmit behavior.")
    p.add_argument("--esp-port", default="/dev/cu.usbmodem101", help="ESP serial port")
    p.add_argument(
        "--flipper-port",
        default="/dev/cu.usbmodemflip_Avalat1",
        help="Flipper serial port",
    )
    p.add_argument("--baud", type=int, default=115200, help="Serial baud")
    return p.parse_args()


def exists_port(path: str) -> bool:
    return Path(path).exists()


def parse_irprobe(line: str) -> tuple[int, int, int] | None:
    m = IRPROBE_RE.search(line)
    if not m:
        return None
    return int(m.group(1)), int(m.group(2)), int(m.group(3))


def read_line_until(ser: serial.Serial, seconds: float, predicate) -> list[str]:
    end = time.time() + seconds
    out: list[str] = []
    while time.time() < end:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        out.append(line)
        if predicate(line):
            break
    return out


def serial_drain(ser: serial.Serial, seconds: float) -> None:
    end = time.time() + seconds
    while time.time() < end:
        _ = ser.read(ser.in_waiting or 1)


def fresh_flipper(ser: serial.Serial) -> None:
    # Pulse control lines to force a fresh banner/prompt state.
    ser.dtr = False
    ser.rts = False
    time.sleep(0.08)
    ser.dtr = True
    ser.rts = True
    time.sleep(0.25)
    serial_drain(ser, 0.9)
    ser.reset_input_buffer()


def esp_baseline_power(esp_port: str, baud: int) -> EspBaselineResult:
    with serial.Serial(esp_port, baud, timeout=0.1) as esp:
        esp.reset_input_buffer()
        esp.write(b"CMD,POWER_TOGGLE\n")
        lines = read_line_until(esp, 4.5, lambda ln: ln.startswith("IRRX,"))

    packed = None
    for ln in lines:
        m = IRRX_PACKED_RE.search(ln)
        if m:
            packed = m.group(1).upper()
            break

    if packed == EXPECTED_PACKED_POWER:
        return EspBaselineResult(True, packed, "ESP TX->RX packed decode matches expected")

    if packed is None:
        return EspBaselineResult(False, None, "No ESP IRRX decode observed for power toggle")

    return EspBaselineResult(False, packed, f"ESP decode mismatch expected {EXPECTED_PACKED_POWER}")


def flipper_tx_to_esp_probe(
    esp_port: str,
    flipper_port: str,
    baud: int,
    method: str,
    command: str,
) -> FlipperToEspResult:
    with serial.Serial(esp_port, baud, timeout=0.1) as esp, serial.Serial(
        flipper_port, baud, timeout=0.1, write_timeout=0.2
    ) as flp:
        fresh_flipper(flp)
        esp.reset_input_buffer()
        flp.reset_input_buffer()

        esp.write(b"CMD,IRRX_PROBE,2200\n")

        write_error = None
        for _ in range(3):
            try:
                flp.write((command + "\r").encode("utf-8"))
            except Exception as exc:
                write_error = str(exc)
                break
            time.sleep(0.12)

        lines = read_line_until(esp, 4.5, lambda ln: ln.startswith("IRPROBE,"))

    irprobe_line = next((ln for ln in lines if ln.startswith("IRPROBE,")), "")
    edges = low = high = 0
    parsed = parse_irprobe(irprobe_line)
    if parsed:
        edges, low, high = parsed

    decoded = next((ln for ln in lines if ln.startswith("IRRX,")), None)

    return FlipperToEspResult(
        method=method,
        command=command,
        edges=edges,
        low_samples=low,
        high_samples=high,
        decoded_irrx=decoded,
        write_error=write_error,
    )


def esp_to_flipper_cli_rx(esp_port: str, flipper_port: str, baud: int) -> EspToFlipperCliRxResult:
    with serial.Serial(esp_port, baud, timeout=0.1) as esp, serial.Serial(
        flipper_port, baud, timeout=0.1, write_timeout=0.2
    ) as flp:
        fresh_flipper(flp)
        esp.reset_input_buffer()
        flp.reset_input_buffer()

        # Attempt to enter RX mode via CLI, then trigger ESP power tx.
        try:
            flp.write(b"ir rx\r")
        except Exception as exc:
            return EspToFlipperCliRxResult(False, f"Flipper write failed: {exc}")

        time.sleep(0.25)
        esp.write(b"CMD,POWER_TOGGLE\n")

        raw = bytearray()
        end = time.time() + 3.5
        while time.time() < end:
            b = flp.read(flp.in_waiting or 1)
            if b:
                raw.extend(b)

        # Stop RX session if it was actually started.
        try:
            flp.write(b"\x03")
        except Exception:
            pass

    text = re.sub(r"\x1b\[[0-9;]*m", "", raw.decode("utf-8", errors="replace"))
    if "NECext" in text:
        return EspToFlipperCliRxResult(True, "Flipper CLI IR RX decoded NECext")
    if text.strip():
        return EspToFlipperCliRxResult(False, f"Flipper output without decode: {text.strip()[:120]}")
    return EspToFlipperCliRxResult(False, "No Flipper output (CLI input channel likely not accepting commands)")


def main() -> int:
    args = parse_args()

    if not exists_port(args.esp_port):
        print(f"FAIL missing ESP port: {args.esp_port}")
        return 2
    if not exists_port(args.flipper_port):
        print(f"FAIL missing Flipper port: {args.flipper_port}")
        return 2

    print(f"ESP port: {args.esp_port}")
    print(f"Flipper port: {args.flipper_port}")
    print("")

    baseline = esp_baseline_power(args.esp_port, args.baud)
    print("[ESP KY-005 -> ESP KY-022 baseline]")
    print(f"ok={baseline.ok} packed={baseline.packed} detail={baseline.detail}")
    print("")

    flp_rx = esp_to_flipper_cli_rx(args.esp_port, args.flipper_port, args.baud)
    print("[ESP -> Flipper CLI IR RX]")
    print(f"ok={flp_rx.ok} detail={flp_rx.detail}")
    print("")

    print("[Flipper CLI TX methods -> ESP KY-022]")
    method_results: list[FlipperToEspResult] = []
    for method, command in FLIPPER_TX_METHODS:
        res = flipper_tx_to_esp_probe(args.esp_port, args.flipper_port, args.baud, method, command)
        method_results.append(res)
        print(
            f"{res.method}: edges={res.edges} low={res.low_samples} high={res.high_samples} "
            f"irrx={res.decoded_irrx or '<none>'} write_err={res.write_error or '<none>'}"
        )

    any_flipper_ir_activity = any(r.edges > 0 or r.decoded_irrx for r in method_results)
    overall_ok = baseline.ok and flp_rx.ok and any_flipper_ir_activity
    print("")
    print(f"SUMMARY baseline_ok={baseline.ok} flipper_cli_rx_ok={flp_rx.ok} flipper_tx_activity={any_flipper_ir_activity}")
    print(f"OVERALL_OK={overall_ok}")
    return 0 if overall_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
