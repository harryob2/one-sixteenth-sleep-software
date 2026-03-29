#!/usr/bin/env python3
"""Live temperature + IR control dashboard for ESP32-C3 B10 controller."""

from __future__ import annotations

import argparse
import datetime as dt
import json
import re
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import serial
from serial.serialutil import SerialException


def iso_now() -> str:
    return dt.datetime.now().isoformat(timespec="seconds")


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

    for pattern in ("cu.usbmodem*", "tty.usbmodem*"):
        matches = sorted(Path("/dev").glob(pattern))
        if matches:
            return str(matches[0])
    return None


def bit_reverse_8(value: int) -> int:
    value &= 0xFF
    out = 0
    for _ in range(8):
        out = (out << 1) | (value & 1)
        value >>= 1
    return out


def nec_ext_packed_hex(address: int, command: int) -> str:
    a_hi = bit_reverse_8((address >> 8) & 0xFF)
    a_lo = bit_reverse_8(address & 0xFF)
    c_hi = bit_reverse_8((command >> 8) & 0xFF)
    c_lo = bit_reverse_8(command & 0xFF)
    packed = (a_lo << 24) | (a_hi << 16) | (c_lo << 8) | c_hi
    return f"{packed:08X}"


def packed_halfword_byte_swap_hex(value_hex: str) -> str:
    x = int(value_hex, 16) & 0xFFFFFFFF
    y = ((x & 0xFF00FF00) >> 8) | ((x & 0x00FF00FF) << 8)
    return f"{y:08X}"


def b10_packed_map() -> dict[str, str]:
    out: dict[str, str] = {}
    for name, cmd in B10_COMMANDS.items():
        canonical = nec_ext_packed_hex(B10_ADDR, cmd)
        out[canonical] = name
        out[packed_halfword_byte_swap_hex(canonical)] = name
    return out


B10_ADDR = 0x4C4D
B10_COMMANDS = {
    "power_toggle": 0x47B8,
    "fan_speed_step": 0x45BA,
    "fan_cycle_step": 0x16E9,
    "timer": 0x0CF3,
    "nion": 0x08F7,
}
B10_PACKED_TO_ACTION = b10_packed_map()
PACKED_HEX_RE = re.compile(r"0x([0-9A-Fa-f]{8})")


class Store:
    def __init__(
        self,
        max_points: int,
        expected_interval_s: float,
        serial_log_path: str | None = "/tmp/one_sixteenth_sleep_serial.log",
        ir_events_log_path: str | None = "/tmp/one_sixteenth_sleep_ir_events.jsonl",
    ):
        self.lock = threading.Lock()
        self.connected = False
        self.port: str | None = None
        self.status = "starting"
        self.display_status = "starting"
        self.expected_interval_s = expected_interval_s
        self.last_line = ""
        self.last_error = ""

        self.sensor_pin: str | None = None
        self.sensor_rom: str | None = None
        self.sensor_found = False

        self.last_update_iso: str | None = None
        self.last_update_unix: float | None = None
        self.latest_temp_c: float | None = None
        self.latest_temp_f: float | None = None
        self.latest_sample_count: int | None = None
        self.latest_ms_since_boot: int | None = None

        # Runtime B10 modeled state reported by firmware
        self.power_on: bool | None = None
        self.fan_speed: int | None = None
        self.fan_cycle: int | None = None
        self.auto_mode: bool | None = None
        self.target_temp_c: float | None = None
        self.state_reason: str | None = None

        self.history: deque[dict[str, Any]] = deque(maxlen=max_points)

        self._pending_cmds: deque[str] = deque()
        self.last_cmd_sent: str | None = None
        self.last_cmd_time_iso: str | None = None

        self.ir_events: deque[dict[str, Any]] = deque(maxlen=240)
        self.ir_tx_count = 0
        self.ir_rx_count = 0
        self.last_ir_event_iso: str | None = None
        self.last_ir_action: str | None = None
        self.last_ir_source: str | None = None
        self.last_ir_packed: str | None = None
        self._recent_tx_packed: deque[tuple[float, str]] = deque(maxlen=96)
        self.local_echo_window_s = 3.0
        self.power_learned_frames: int | None = None
        self.power_learned_repeat: int | None = None
        self.power_learned_gap_ms: int | None = None
        self.power_learned_cfg_reason: str | None = None
        self.serial_log_path = serial_log_path
        self.ir_events_log_path = ir_events_log_path
        self.last_log_error = ""

    @staticmethod
    def _next_level(current: int) -> int:
        return 1 if current >= 4 else (current + 1)

    def _log_ir_event_locked(
        self,
        direction: str,
        source: str,
        packed: str | None,
        action: str | None,
        line: str,
    ) -> None:
        evt = {
            "ts": iso_now(),
            "dir": direction,
            "source": source,
            "packed": packed,
            "action": action,
            "line": line,
        }
        self.ir_events.append(evt)
        self.last_ir_event_iso = evt["ts"]
        self.last_ir_action = action
        self.last_ir_source = source
        self.last_ir_packed = packed
        if self.ir_events_log_path:
            try:
                p = Path(self.ir_events_log_path)
                p.parent.mkdir(parents=True, exist_ok=True)
                with p.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(evt, ensure_ascii=True) + "\n")
            except Exception as exc:
                self.last_log_error = f"ir_events_log:{exc}"

    def _append_serial_log_locked(self, line: str) -> None:
        if not self.serial_log_path:
            return
        try:
            p = Path(self.serial_log_path)
            p.parent.mkdir(parents=True, exist_ok=True)
            with p.open("a", encoding="utf-8") as f:
                f.write(f"{iso_now()} | {line}\n")
        except Exception as exc:
            self.last_log_error = f"serial_log:{exc}"

    def _prune_recent_tx_locked(self) -> None:
        cutoff = time.time() - max(8.0, self.local_echo_window_s + 1.0)
        while self._recent_tx_packed and self._recent_tx_packed[0][0] < cutoff:
            self._recent_tx_packed.popleft()

    def _classify_rx_source_locked(self, packed: str | None) -> str:
        if not packed:
            return "unknown"
        self._prune_recent_tx_locked()
        now = time.time()
        for ts, tx_packed in reversed(self._recent_tx_packed):
            if tx_packed == packed and (now - ts) <= self.local_echo_window_s:
                return "local_echo"
        return "external_remote"

    def _apply_external_remote_action_locked(self, action: str | None) -> None:
        if action == "power_toggle":
            if self.power_on is not None:
                self.power_on = not self.power_on
        elif action == "fan_speed_step":
            if isinstance(self.fan_speed, int):
                self.fan_speed = self._next_level(self.fan_speed)
        elif action == "fan_cycle_step":
            if isinstance(self.fan_cycle, int):
                self.fan_cycle = self._next_level(self.fan_cycle)
        else:
            return
        self.state_reason = f"ir_external_{action}"
        self.status = "ok"
        self._refresh_display_status_locked()

    def clear_ir_log(self) -> None:
        with self.lock:
            self.ir_events.clear()
            self.ir_tx_count = 0
            self.ir_rx_count = 0
            self.last_ir_event_iso = None
            self.last_ir_action = None
            self.last_ir_source = None
            self.last_ir_packed = None
            self._recent_tx_packed.clear()

    def mark_connection(self, connected: bool, port: str | None, status: str) -> None:
        with self.lock:
            self.connected = connected
            self.port = port
            self.status = status
            self._refresh_display_status_locked()

    def enqueue_cmd(self, cmd: str) -> None:
        with self.lock:
            self._pending_cmds.append(cmd)

    def pop_cmd(self) -> str | None:
        with self.lock:
            if not self._pending_cmds:
                return None
            cmd = self._pending_cmds.popleft()
            self.last_cmd_sent = cmd
            self.last_cmd_time_iso = iso_now()
            return cmd

    def _refresh_display_status_locked(self) -> None:
        age_seconds = None
        if self.last_update_unix is not None:
            age_seconds = time.time() - self.last_update_unix

        fresh_limit = max(15.0, self.expected_interval_s * 1.8)
        is_fresh = bool(age_seconds is not None and age_seconds <= fresh_limit)

        display = self.status
        if self.connected and self.latest_temp_c is not None and not is_fresh:
            display = "stale_data"
        self.display_status = display

    def process_line(self, line: str) -> None:
        line = line.strip()
        if not line:
            return

        with self.lock:
            self.last_line = line
            self._append_serial_log_locked(line)

            if line.startswith("CFG,POWER_LEARNED,"):
                m = re.search(r"^CFG,POWER_LEARNED,(\d+),(\d+),(\d+)(?:,reason=(.*))?$", line)
                if m:
                    self.power_learned_frames = int(m.group(1))
                    self.power_learned_repeat = int(m.group(2))
                    self.power_learned_gap_ms = int(m.group(3))
                    self.power_learned_cfg_reason = (m.group(4) or "").strip() or None
                    self.status = "ok"
                    self._refresh_display_status_locked()
                return

            if line.startswith("IRTX,"):
                packed_match = PACKED_HEX_RE.search(line)
                packed = packed_match.group(1).upper() if packed_match else None
                action = B10_PACKED_TO_ACTION.get(packed) if packed else None
                if packed:
                    self._recent_tx_packed.append((time.time(), packed))
                    self._prune_recent_tx_locked()
                self.ir_tx_count += 1
                self._log_ir_event_locked("TX", "esp_tx", packed, action, line)
                self.status = "ok"
                self._refresh_display_status_locked()
                return

            if line.startswith("IRRX,"):
                packed_match = PACKED_HEX_RE.search(line)
                packed = packed_match.group(1).upper() if packed_match else None
                if packed == "FFFFFFFF":
                    # Decoder filler/repeat noise; keep raw line in serial log but avoid polluting IR event list.
                    return
                action = B10_PACKED_TO_ACTION.get(packed) if packed else None
                source = self._classify_rx_source_locked(packed)
                self.ir_rx_count += 1
                self._log_ir_event_locked("RX", source, packed, action, line)
                if source == "external_remote":
                    self._apply_external_remote_action_locked(action)
                self.status = "ok"
                self._refresh_display_status_locked()
                return

            if line.startswith("# sensor_found"):
                pin_match = re.search(r"pin=(\d+)", line)
                rom_match = re.search(r"rom=([0-9A-Fa-f:]+)", line)
                if pin_match:
                    self.sensor_pin = pin_match.group(1)
                if rom_match:
                    self.sensor_rom = rom_match.group(1).upper()
                self.sensor_found = True
                self.status = "sensor_found"
                self._refresh_display_status_locked()
                return

            if "waiting for download" in line.lower() or "download(usb/uart0/1)" in line.lower():
                self.status = "download_mode"
                self._refresh_display_status_locked()
                return

            if line.startswith("# sensor_not_found"):
                self.sensor_found = False
                self.status = "sensor_not_found"
                self._refresh_display_status_locked()
                return

            if line.startswith("CMDERR,"):
                self.last_error = line
                self.status = "cmd_error"
                self._refresh_display_status_locked()
                return

            if line.startswith("ACK,"):
                self.status = "ok"
                self._refresh_display_status_locked()
                return

            if line.startswith("ERR,"):
                parts = line.split(",", 3)
                err = parts[3] if len(parts) == 4 else "UNKNOWN"
                self.status = f"error:{err}"
                self._refresh_display_status_locked()
                return

            if line.startswith("LOG,"):
                parts = line.split(",", 3)
                if len(parts) != 4:
                    return
                try:
                    sample_count = int(parts[1])
                    ms_since_boot = int(parts[2])
                    temp_c = float(parts[3])
                except ValueError:
                    return

                temp_f = (temp_c * 9.0 / 5.0) + 32.0
                now_iso = iso_now()
                now_unix = time.time()

                if self.history:
                    prev_ms = self.history[-1].get("ms_since_boot")
                    if isinstance(prev_ms, int) and ms_since_boot > prev_ms:
                        inferred = (ms_since_boot - prev_ms) / 1000.0
                        if 1.0 <= inferred <= 600.0:
                            self.expected_interval_s = round((self.expected_interval_s * 0.8) + (inferred * 0.2), 1)

                self.latest_sample_count = sample_count
                self.latest_ms_since_boot = ms_since_boot
                self.latest_temp_c = temp_c
                self.latest_temp_f = temp_f
                self.last_update_iso = now_iso
                self.last_update_unix = now_unix
                self.status = "ok"
                self.history.append(
                    {
                        "host_timestamp_iso": now_iso,
                        "sample_count": sample_count,
                        "ms_since_boot": ms_since_boot,
                        "temp_c": temp_c,
                        "temp_f": temp_f,
                    }
                )
                self._refresh_display_status_locked()
                return

            if line.startswith("STATE,"):
                # STATE,<ms>,<power>,<fan_speed>,<fan_cycle>,<auto>,<target_c>,<temp_c_or_nan>,<sensor_found>,<reason>
                parts = line.split(",", 9)
                if len(parts) < 10:
                    return
                try:
                    self.power_on = parts[2].strip() == "1"
                    self.fan_speed = int(parts[3])
                    self.fan_cycle = int(parts[4])
                    self.auto_mode = parts[5].strip() == "1"
                    self.target_temp_c = float(parts[6])
                    temp_field = parts[7].strip().lower()
                    if temp_field != "nan":
                        self.latest_temp_c = float(temp_field)
                        self.latest_temp_f = (self.latest_temp_c * 9.0 / 5.0) + 32.0
                    self.sensor_found = parts[8].strip() == "1"
                    self.state_reason = parts[9].strip()
                    self.status = "ok"
                except Exception:
                    return
                self._refresh_display_status_locked()
                return

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            age_seconds = None
            if self.last_update_unix is not None:
                age_seconds = round(time.time() - self.last_update_unix, 1)

            fresh_limit = max(15.0, self.expected_interval_s * 1.8)
            is_fresh = bool(age_seconds is not None and age_seconds <= fresh_limit)
            seconds_to_next_sample = None
            if age_seconds is not None:
                seconds_to_next_sample = max(0.0, round(self.expected_interval_s - age_seconds, 1))

            return {
                "connected": self.connected,
                "port": self.port,
                "status": self.status,
                "display_status": self.display_status,
                "last_line": self.last_line,
                "last_error": self.last_error,
                "last_log_error": self.last_log_error,
                "serial_log_path": self.serial_log_path,
                "ir_events_log_path": self.ir_events_log_path,
                "sensor_pin": self.sensor_pin,
                "sensor_rom": self.sensor_rom,
                "sensor_found": self.sensor_found,
                "latest_temp_c": self.latest_temp_c,
                "latest_temp_f": self.latest_temp_f,
                "latest_sample_count": self.latest_sample_count,
                "latest_ms_since_boot": self.latest_ms_since_boot,
                "last_update_iso": self.last_update_iso,
                "age_seconds": age_seconds,
                "is_fresh": is_fresh,
                "fresh_limit_seconds": fresh_limit,
                "expected_interval_seconds": self.expected_interval_s,
                "seconds_to_next_sample": seconds_to_next_sample,
                "power_on": self.power_on,
                "fan_speed": self.fan_speed,
                "fan_cycle": self.fan_cycle,
                "auto_mode": self.auto_mode,
                "target_temp_c": self.target_temp_c,
                "state_reason": self.state_reason,
                "last_cmd_sent": self.last_cmd_sent,
                "last_cmd_time_iso": self.last_cmd_time_iso,
                "ir_tx_count": self.ir_tx_count,
                "ir_rx_count": self.ir_rx_count,
                "last_ir_event_iso": self.last_ir_event_iso,
                "last_ir_action": self.last_ir_action,
                "last_ir_source": self.last_ir_source,
                "last_ir_packed": self.last_ir_packed,
                "power_learned_frames": self.power_learned_frames,
                "power_learned_repeat": self.power_learned_repeat,
                "power_learned_gap_ms": self.power_learned_gap_ms,
                "power_learned_cfg_reason": self.power_learned_cfg_reason,
                "ir_events": list(self.ir_events),
                "history": list(self.history),
            }


def serial_reader(store: Store, stop_event: threading.Event, explicit_port: str | None, baud: int) -> None:
    while not stop_event.is_set():
        port = explicit_port or find_esp32_port()
        if not port:
            store.mark_connection(False, None, "no_port")
            time.sleep(1.0)
            continue

        ser = serial.Serial()
        ser.port = port
        ser.baudrate = baud
        ser.timeout = 0.2
        ser.rtscts = False
        ser.dsrdtr = False
        ser.dtr = False
        ser.rts = False

        try:
            ser.open()
            store.mark_connection(True, port, "connected")
            try:
                ser.write(b"CMD,STATE\n")
                ser.write(b"CMD,POWER_LEARNED_CFG\n")
            except Exception:
                pass

            while not stop_event.is_set():
                cmd = store.pop_cmd()
                if cmd:
                    ser.write((cmd + "\n").encode("utf-8"))

                raw = ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        store.process_line(line)

        except SerialException as exc:
            txt = str(exc).lower()
            if "resource busy" in txt or "multiple access" in txt:
                store.mark_connection(False, port, "port_busy")
            else:
                store.mark_connection(False, port, f"serial_error:{exc}")
            time.sleep(1.0)
        except Exception as exc:
            store.mark_connection(False, port, f"serial_error:{exc}")
            time.sleep(1.0)
        finally:
            try:
                if ser.is_open:
                    ser.close()
            except Exception:
                pass


def cmd_from_action(payload: dict[str, Any]) -> tuple[bool, str]:
    action = str(payload.get("action", "")).strip().lower()

    if action == "ping":
        return True, "CMD,PING"
    if action == "state":
        return True, "CMD,STATE"
    if action == "sensor_rescan":
        return True, "CMD,SENSOR_RESCAN"
    if action == "sensor_scan":
        return True, "CMD,SENSOR_SCAN"
    if action == "power_toggle":
        return True, "CMD,POWER_TOGGLE"
    if action == "power_learned":
        return True, "CMD,POWER_LEARNED"
    if action == "fan_speed_learned":
        return True, "CMD,FAN_SPEED_LEARNED"
    if action == "fan_cycle_learned":
        return True, "CMD,FAN_CYCLE_LEARNED"
    if action == "set_power_learned_cfg":
        try:
            frames = int(payload.get("frames"))
            repeat = int(payload.get("repeat"))
            gap_ms = int(payload.get("gap_ms"))
        except Exception:
            return False, "missing frames/repeat/gap_ms"
        return True, f"CMD,POWER_LEARNED_CFG,{frames},{repeat},{gap_ms}"
    if action == "fan_speed_step":
        return True, "CMD,FAN_SPEED_STEP"
    if action == "fan_cycle_step":
        return True, "CMD,FAN_CYCLE_STEP"

    if action == "set_fan_speed":
        try:
            level = int(payload.get("level"))
        except Exception:
            return False, "missing level"
        return True, f"CMD,SET_FAN_SPEED,{level}"

    if action == "set_fan_cycle":
        try:
            level = int(payload.get("level"))
        except Exception:
            return False, "missing level"
        return True, f"CMD,SET_FAN_CYCLE,{level}"

    if action == "sync_state":
        power = payload.get("power", 1)
        speed = payload.get("fan_speed", 3)
        cycle = payload.get("fan_cycle", 3)
        power_int = 1 if str(power).lower() in {"1", "on", "true", "yes"} else 0
        try:
            speed_i = int(speed)
            cycle_i = int(cycle)
        except Exception:
            return False, "invalid sync values"
        return True, f"CMD,SET_STATE,{power_int},{speed_i},{cycle_i}"

    if action == "set_target":
        try:
            target = float(payload.get("target_c"))
        except Exception:
            return False, "missing target_c"
        return True, f"CMD,TARGET,{target:.3f}"

    if action == "auto_on":
        try:
            target = float(payload.get("target_c"))
            return True, f"CMD,AUTO,ON,{target:.3f}"
        except Exception:
            return True, "CMD,AUTO,ON"

    if action == "auto_off":
        return True, "CMD,AUTO,OFF"

    if action == "raw_cmd":
        cmd = str(payload.get("cmd", "")).strip()
        if not cmd:
            return False, "missing cmd"
        if not cmd.upper().startswith("CMD,"):
            return False, "raw cmd must start with CMD,"
        return True, cmd

    return False, f"unknown action: {action}"


HTML = """<!doctype html>
<html>
<head>
  <meta charset=\"utf-8\">
  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">
  <title>One Sixteenth Sleep Dashboard</title>
  <style>
    :root {
      --ink: #e5e7eb;
      --sub: #93a4b5;
      --ok: #22c55e;
      --bad: #ef4444;
      --card: rgba(17,24,39,0.92);
      --border: #23314d;
      --line: #38bdf8;
    }
    body {
      margin: 0;
      font-family: ui-sans-serif, -apple-system, Segoe UI, Helvetica, Arial, sans-serif;
      color: var(--ink);
      background: radial-gradient(circle at top, #1f2937, #0b1022);
    }
    .wrap { max-width: 1100px; margin: 22px auto; padding: 0 14px; }
    .grid { display: grid; gap: 10px; grid-template-columns: repeat(auto-fit, minmax(190px, 1fr)); margin-bottom: 10px; }
    .card { background: var(--card); border: 1px solid var(--border); border-radius: 12px; padding: 12px; }
    .label { color: var(--sub); font-size: 11px; text-transform: uppercase; letter-spacing: .08em; }
    .value { font-size: 24px; font-weight: 700; margin-top: 7px; }
    .value.small { font-size: 15px; font-weight: 600; }
    .ok { color: var(--ok); }
    .bad { color: var(--bad); }

    .controls { display: grid; gap: 10px; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); margin-bottom: 10px; }
    .group { background: var(--card); border: 1px solid var(--border); border-radius: 12px; padding: 12px; }
    .group h3 { margin: 0 0 10px 0; font-size: 14px; color: var(--sub); font-weight: 700; letter-spacing: .04em; }
    .row { display: flex; gap: 8px; flex-wrap: wrap; margin-bottom: 8px; }

    button, select, input[type=number] {
      background: #111827;
      color: var(--ink);
      border: 1px solid #2d4369;
      border-radius: 8px;
      padding: 8px 10px;
      font-size: 13px;
    }
    button { cursor: pointer; }
    button:hover { border-color: #4f81c9; }
    button:active { transform: translateY(1px); }

    canvas { width: 100%; height: 280px; display: block; background: #0b1327; border: 1px solid var(--border); border-radius: 12px; }
    .log {
      margin: 0;
      min-height: 180px;
      max-height: 340px;
      overflow: auto;
      white-space: pre-wrap;
      word-break: break-word;
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      font-size: 12px;
      line-height: 1.35;
      background: #0b1327;
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 10px;
      color: #d6e1f2;
    }
    .foot { margin-top: 8px; color: var(--sub); font-size: 12px; }
  </style>
</head>
<body>
  <div class=\"wrap\">
    <div class=\"grid\">
      <div class=\"card\"><div class=\"label\">Current Temperature</div><div id=\"temp\" class=\"value\">--</div></div>
      <div class=\"card\"><div class=\"label\">Status</div><div id=\"status\" class=\"value small\">starting</div></div>
      <div class=\"card\"><div class=\"label\">Power</div><div id=\"power\" class=\"value small\">--</div></div>
      <div class=\"card\"><div class=\"label\">Fan Speed</div><div id=\"fanSpeed\" class=\"value small\">--</div></div>
      <div class=\"card\"><div class=\"label\">Fan Cycle</div><div id=\"fanCycle\" class=\"value small\">--</div></div>
      <div class=\"card\"><div class=\"label\">Auto / Target</div><div id=\"auto\" class=\"value small\">--</div></div>
      <div class=\"card\"><div class=\"label\">Sensor</div><div id=\"sensor\" class=\"value small\">--</div></div>
      <div class=\"card\"><div class=\"label\">Last Update</div><div id=\"updated\" class=\"value small\">--</div></div>
      <div class=\"card\"><div class=\"label\">IR Traffic</div><div id=\"irCounts\" class=\"value small\">TX -- | RX --</div></div>
      <div class=\"card\"><div class=\"label\">Last IR RX</div><div id=\"irLast\" class=\"value small\">--</div></div>
      <div class=\"card\"><div class=\"label\">Learned Power TX Profile</div><div id=\"learnedCfg\" class=\"value small\">frames -- | repeat -- | gap --</div></div>
    </div>

    <div class=\"controls\">
      <div class=\"group\">
        <h3>Manual Control</h3>
        <div class=\"row\">
          <button id=\"btnPower\">Power Toggle</button>
          <button id=\"btnPowerLearned\">Power (Learned)</button>
          <button id=\"btnSpeedStep\">Fan Speed (Learned)</button>
          <button id=\"btnCycleStep\">Fan Cycle (Learned)</button>
        </div>
        <div class=\"row\">
          <select id=\"setSpeed\"><option>1</option><option>2</option><option>3</option><option>4</option></select>
          <button id=\"btnSetSpeed\">Set Speed</button>
          <select id=\"setCycle\"><option>1</option><option>2</option><option>3</option><option>4</option></select>
          <button id=\"btnSetCycle\">Set Cycle</button>
        </div>
      </div>

      <div class=\"group\">
        <h3>State Sync</h3>
        <div class=\"row\">
          <select id=\"syncPower\"><option value=\"1\">Power On</option><option value=\"0\">Power Off</option></select>
          <select id=\"syncSpeed\"><option>1</option><option>2</option><option>3</option><option>4</option></select>
          <select id=\"syncCycle\"><option>1</option><option>2</option><option>3</option><option>4</option></select>
          <button id=\"btnSync\">Sync State (No IR)</button>
        </div>
      </div>

      <div class=\"group\">
        <h3>Auto Target</h3>
        <div class=\"row\">
          <input id=\"target\" type=\"number\" step=\"0.1\" value=\"20.0\">
          <button id=\"btnSetTarget\">Set Target</button>
          <button id=\"btnAutoOn\">Auto ON</button>
          <button id=\"btnAutoOff\">Auto OFF</button>
        </div>
      </div>

      <div class=\"group\">
        <h3>Diagnostics</h3>
        <div class=\"row\">
          <button id=\"btnState\">Request State</button>
          <button id=\"btnSensorRescan\">Sensor Rescan</button>
          <button id=\"btnSensorScan\">Sensor Pin Scan</button>
          <button id=\"btnPing\">Ping</button>
          <button id=\"btnClearIrLog\">Clear IR Log</button>
        </div>
        <div class=\"row\">
          <input id=\"rawCmd\" type=\"text\" value=\"CMD,STATE\" style=\"min-width: 240px; flex: 1;\">
          <button id=\"btnRawCmd\">Send Raw CMD</button>
        </div>
      </div>

      <div class=\"group\">
        <h3>Learned TX Tuning (Power/Fan)</h3>
        <div class=\"row\">
          <label style=\"display:flex;align-items:center;gap:6px;\">Frames <input id=\"lpFrames\" type=\"number\" min=\"1\" max=\"40\" step=\"1\" value=\"1\" style=\"width:84px;\"></label>
          <label style=\"display:flex;align-items:center;gap:6px;\">Repeat <input id=\"lpRepeat\" type=\"number\" min=\"0\" max=\"6\" step=\"1\" value=\"2\" style=\"width:84px;\"></label>
          <label style=\"display:flex;align-items:center;gap:6px;\">Gap ms <input id=\"lpGap\" type=\"number\" min=\"5\" max=\"1000\" step=\"5\" value=\"45\" style=\"width:96px;\"></label>
        </div>
        <div class=\"row\">
          <button id=\"btnApplyLearnedCfg\">Apply Learned Profile</button>
          <button id=\"btnApplyAndSendLearned\">Apply + Send Learned Power</button>
        </div>
      </div>
    </div>

    <canvas id=\"chart\"></canvas>
    <div class=\"foot\" id=\"foot\">Waiting for data…</div>
    <div class=\"foot\" id=\"cmdOut\"></div>
    <div class=\"group\" style=\"margin-top: 10px;\">
      <h3>IR Event Log (TX/RX)</h3>
      <pre id=\"irLog\" class=\"log\">No IR events yet.</pre>
    </div>
  </div>

  <script>
    const tempEl = document.getElementById('temp');
    const statusEl = document.getElementById('status');
    const powerEl = document.getElementById('power');
    const fanSpeedEl = document.getElementById('fanSpeed');
    const fanCycleEl = document.getElementById('fanCycle');
    const autoEl = document.getElementById('auto');
    const sensorEl = document.getElementById('sensor');
    const updatedEl = document.getElementById('updated');
    const irCountsEl = document.getElementById('irCounts');
    const irLastEl = document.getElementById('irLast');
    const learnedCfgEl = document.getElementById('learnedCfg');
    const footEl = document.getElementById('foot');
    const cmdOutEl = document.getElementById('cmdOut');
    const irLogEl = document.getElementById('irLog');
    const lpFramesEl = document.getElementById('lpFrames');
    const lpRepeatEl = document.getElementById('lpRepeat');
    const lpGapEl = document.getElementById('lpGap');
    let learnedCfgEditingUntil = 0;

    const canvas = document.getElementById('chart');
    const ctx = canvas.getContext('2d');

    function markLearnedCfgEditing() {
      learnedCfgEditingUntil = Date.now() + 5000;
    }

    [lpFramesEl, lpRepeatEl, lpGapEl].forEach((el) => {
      el.addEventListener('focus', markLearnedCfgEditing);
      el.addEventListener('input', markLearnedCfgEditing);
      el.addEventListener('keydown', markLearnedCfgEditing);
    });

    function resizeCanvas() {
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      canvas.width = Math.floor(rect.width * dpr);
      canvas.height = Math.floor(rect.height * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }

    function drawChart(history) {
      const w = canvas.getBoundingClientRect().width;
      const h = canvas.getBoundingClientRect().height;
      ctx.clearRect(0, 0, w, h);

      if (!history || history.length < 2) {
        ctx.fillStyle = '#93a4b5';
        ctx.font = '14px sans-serif';
        ctx.fillText('Need at least 2 readings for chart', 14, 24);
        return;
      }

      const pad = 28;
      const values = history.map(p => p.temp_c);
      let min = Math.min(...values);
      let max = Math.max(...values);
      if (Math.abs(max - min) < 0.3) { min -= 0.15; max += 0.15; }

      ctx.strokeStyle = '#1f2f4a';
      ctx.lineWidth = 1;
      for (let i = 0; i <= 4; i++) {
        const y = pad + ((h - pad * 2) * i / 4);
        ctx.beginPath();
        ctx.moveTo(pad, y);
        ctx.lineTo(w - pad, y);
        ctx.stroke();
      }

      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2;
      ctx.beginPath();
      history.forEach((p, i) => {
        const x = pad + (i * (w - pad * 2) / (history.length - 1));
        const y = pad + (max - p.temp_c) * (h - pad * 2) / (max - min);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();

      ctx.fillStyle = '#93a4b5';
      ctx.font = '12px sans-serif';
      ctx.fillText(`${max.toFixed(2)} C`, 8, 16);
      ctx.fillText(`${min.toFixed(2)} C`, 8, h - 8);
    }

    async function postCmd(payload) {
      try {
        const res = await fetch('/api/cmd', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(payload)
        });
        const data = await res.json();
        cmdOutEl.textContent = `${new Date().toLocaleTimeString()} | ${data.ok ? 'OK' : 'ERR'} | ${data.message || data.cmd || ''}`;
        return data;
      } catch (e) {
        cmdOutEl.textContent = `${new Date().toLocaleTimeString()} | ERR | ${e}`;
        return { ok: false, message: String(e) };
      }
    }

    document.getElementById('btnPower').onclick = () => postCmd({ action: 'power_toggle' });
    document.getElementById('btnPowerLearned').onclick = () => postCmd({ action: 'power_learned' });
    document.getElementById('btnSpeedStep').onclick = () => postCmd({ action: 'fan_speed_learned' });
    document.getElementById('btnCycleStep').onclick = () => postCmd({ action: 'fan_cycle_learned' });

    document.getElementById('btnSetSpeed').onclick = () => postCmd({
      action: 'set_fan_speed',
      level: parseInt(document.getElementById('setSpeed').value, 10)
    });

    document.getElementById('btnSetCycle').onclick = () => postCmd({
      action: 'set_fan_cycle',
      level: parseInt(document.getElementById('setCycle').value, 10)
    });

    document.getElementById('btnSync').onclick = () => postCmd({
      action: 'sync_state',
      power: document.getElementById('syncPower').value,
      fan_speed: parseInt(document.getElementById('syncSpeed').value, 10),
      fan_cycle: parseInt(document.getElementById('syncCycle').value, 10)
    });

    document.getElementById('btnSetTarget').onclick = () => postCmd({
      action: 'set_target',
      target_c: parseFloat(document.getElementById('target').value)
    });

    document.getElementById('btnAutoOn').onclick = () => postCmd({
      action: 'auto_on',
      target_c: parseFloat(document.getElementById('target').value)
    });

    document.getElementById('btnAutoOff').onclick = () => postCmd({ action: 'auto_off' });
    document.getElementById('btnState').onclick = () => postCmd({ action: 'state' });
    document.getElementById('btnSensorRescan').onclick = () => postCmd({ action: 'sensor_rescan' });
    document.getElementById('btnSensorScan').onclick = () => postCmd({ action: 'sensor_scan' });
    document.getElementById('btnPing').onclick = () => postCmd({ action: 'ping' });
    document.getElementById('btnClearIrLog').onclick = () => postCmd({ action: 'clear_ir_log' });
    document.getElementById('btnRawCmd').onclick = () => postCmd({
      action: 'raw_cmd',
      cmd: document.getElementById('rawCmd').value
    });
    document.getElementById('btnApplyLearnedCfg').onclick = () => postCmd({
      action: 'set_power_learned_cfg',
      frames: parseInt(lpFramesEl.value, 10),
      repeat: parseInt(lpRepeatEl.value, 10),
      gap_ms: parseInt(lpGapEl.value, 10)
    });
    document.getElementById('btnApplyAndSendLearned').onclick = async () => {
      await postCmd({
        action: 'set_power_learned_cfg',
        frames: parseInt(lpFramesEl.value, 10),
        repeat: parseInt(lpRepeatEl.value, 10),
        gap_ms: parseInt(lpGapEl.value, 10)
      });
      await postCmd({ action: 'power_learned' });
    };

    async function tick() {
      try {
        const res = await fetch('/api/state', { cache: 'no-store' });
        const s = await res.json();

        if (typeof s.latest_temp_c === 'number' && typeof s.latest_temp_f === 'number') {
          tempEl.textContent = `${s.latest_temp_c.toFixed(3)} C / ${s.latest_temp_f.toFixed(2)} F`;
        } else {
          tempEl.textContent = '--';
        }

        const effectiveStatus = s.display_status || s.status;
        const ok = (effectiveStatus === 'ok' || effectiveStatus === 'sensor_found') && s.is_fresh;
        statusEl.textContent = `${effectiveStatus} (${s.connected ? 'connected' : 'disconnected'})`;
        statusEl.className = `value small ${ok ? 'ok' : 'bad'}`;

        powerEl.textContent = (s.power_on === null || s.power_on === undefined) ? '--' : (s.power_on ? 'ON' : 'OFF');
        fanSpeedEl.textContent = (s.fan_speed ?? '--');
        fanCycleEl.textContent = (s.fan_cycle ?? '--');

        const autoMode = (s.auto_mode === null || s.auto_mode === undefined) ? '--' : (s.auto_mode ? 'ON' : 'OFF');
        const target = (typeof s.target_temp_c === 'number') ? `${s.target_temp_c.toFixed(2)} C` : '--';
        autoEl.textContent = `${autoMode} / ${target}`;

        sensorEl.textContent = (s.sensor_pin && s.sensor_rom) ? `GPIO${s.sensor_pin} | ${s.sensor_rom}` : 'unknown';

        if (s.last_update_iso) {
          const eta = typeof s.seconds_to_next_sample === 'number' ? ` | next ~${s.seconds_to_next_sample.toFixed(1)}s` : '';
          updatedEl.textContent = `${s.last_update_iso} (${s.age_seconds}s ago${eta})`;
        } else {
          updatedEl.textContent = '--';
        }

        const txCount = Number.isFinite(s.ir_tx_count) ? s.ir_tx_count : 0;
        const rxCount = Number.isFinite(s.ir_rx_count) ? s.ir_rx_count : 0;
        irCountsEl.textContent = `TX ${txCount} | RX ${rxCount}`;

        if (s.last_ir_event_iso || s.last_ir_packed || s.last_ir_action) {
          const action = s.last_ir_action || '-';
          const packed = s.last_ir_packed ? `0x${s.last_ir_packed}` : '-';
          const source = s.last_ir_source || '-';
          irLastEl.textContent = `${action} | ${packed} | ${source}`;
        } else {
          irLastEl.textContent = '--';
        }

        const events = Array.isArray(s.ir_events) ? s.ir_events : [];
        const lines = events.slice(-48).reverse().map((e) => {
          const ts = e.ts || '--';
          const dir = e.dir || '--';
          const src = e.source || '--';
          const action = e.action || '--';
          const packed = e.packed ? `0x${e.packed}` : '--';
          const line = e.line || '--';
          return `${ts} | ${dir} | ${src} | ${action} | ${packed}\\n  ${line}`;
        });
        irLogEl.textContent = lines.length ? lines.join('\\n\\n') : 'No IR events yet.';

        const cfgFrames = Number.isFinite(s.power_learned_frames) ? s.power_learned_frames : null;
        const cfgRepeat = Number.isFinite(s.power_learned_repeat) ? s.power_learned_repeat : null;
        const cfgGap = Number.isFinite(s.power_learned_gap_ms) ? s.power_learned_gap_ms : null;
        const cfgReason = s.power_learned_cfg_reason || '-';
        learnedCfgEl.textContent = `frames ${cfgFrames ?? '--'} | repeat ${cfgRepeat ?? '--'} | gap ${cfgGap ?? '--'}ms | ${cfgReason}`;
        const editing = Date.now() < learnedCfgEditingUntil ||
          document.activeElement === lpFramesEl ||
          document.activeElement === lpRepeatEl ||
          document.activeElement === lpGapEl;
        if (!editing) {
          if (cfgFrames !== null) lpFramesEl.value = String(cfgFrames);
          if (cfgRepeat !== null) lpRepeatEl.value = String(cfgRepeat);
          if (cfgGap !== null) lpGapEl.value = String(cfgGap);
        }

        footEl.textContent = `Port: ${s.port || 'none'} | Interval ~${s.expected_interval_seconds || '?'}s | Last: ${s.last_line || 'none'} | Reason: ${s.state_reason || '-'}`;
        drawChart(s.history || []);
      } catch (e) {
        statusEl.textContent = 'dashboard_fetch_error';
        statusEl.className = 'value small bad';
      }
    }

    resizeCanvas();
    window.addEventListener('resize', resizeCanvas);
    tick();
    setInterval(tick, 2000);
  </script>
</body>
</html>
"""


CONSUMER_HTML = """<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>One Sixteenth Sleep Control</title>
  <style>
    :root {
      --bg: #f6f8fb;
      --panel: #ffffff;
      --ink: #0f172a;
      --sub: #64748b;
      --line: #e2e8f0;
      --brand: #0ea5e9;
      --brand-soft: rgba(14, 165, 233, 0.12);
      --good: #16a34a;
      --good-soft: rgba(22, 163, 74, 0.22);
      --off: #dc2626;
      --off-soft: rgba(220, 38, 38, 0.18);
      --card-shadow: 0 12px 40px rgba(15, 23, 42, 0.07);
    }
    body[data-theme="dark"] {
      --bg: #0b1220;
      --panel: #111b2f;
      --ink: #e5ecf8;
      --sub: #93a4b9;
      --line: #223149;
      --brand: #38bdf8;
      --brand-soft: rgba(56, 189, 248, 0.18);
      --good: #22c55e;
      --good-soft: rgba(34, 197, 94, 0.25);
      --off: #ef4444;
      --off-soft: rgba(239, 68, 68, 0.22);
      --card-shadow: 0 16px 48px rgba(2, 6, 23, 0.45);
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: "Manrope", "Avenir Next", "Segoe UI", sans-serif;
      background: radial-gradient(1200px 700px at 10% -20%, var(--brand-soft), transparent), var(--bg);
      color: var(--ink);
      min-height: 100vh;
      padding: 24px;
    }
    .shell {
      max-width: 980px;
      margin: 0 auto;
      background: var(--panel);
      border: 1px solid var(--line);
      border-radius: 24px;
      box-shadow: var(--card-shadow);
      padding: 20px;
    }
    .top {
      display: flex;
      justify-content: space-between;
      align-items: center;
      gap: 12px;
      margin-bottom: 16px;
    }
    .title-wrap h1 {
      margin: 0;
      font-size: 1.25rem;
      letter-spacing: 0.02em;
    }
    .sub {
      margin-top: 4px;
      color: var(--sub);
      font-size: 0.92rem;
    }
    .status {
      display: inline-flex;
      align-items: center;
      gap: 6px;
      padding: 7px 10px;
      border-radius: 999px;
      border: 1px solid var(--line);
      color: var(--sub);
      font-size: 0.82rem;
    }
    .dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      background: var(--off);
    }
    .status.ok .dot { background: var(--good); }
    .tools { display: flex; gap: 8px; align-items: center; }
    .tool-btn {
      border: 1px solid var(--line);
      background: transparent;
      color: var(--ink);
      border-radius: 10px;
      padding: 8px 12px;
      cursor: pointer;
      font-weight: 600;
    }
    .cards {
      display: grid;
      grid-template-columns: repeat(3, minmax(0, 1fr));
      gap: 12px;
      margin-top: 8px;
    }
    .card {
      border: 1px solid var(--line);
      border-radius: 18px;
      padding: 16px;
      background: linear-gradient(180deg, transparent, rgba(2, 6, 23, 0.02));
    }
    .card h2 {
      margin: 0 0 12px 0;
      font-size: 0.9rem;
      text-transform: uppercase;
      letter-spacing: 0.08em;
      color: var(--sub);
      font-weight: 700;
    }
    .big {
      font-size: 2.2rem;
      font-weight: 800;
      line-height: 1;
      margin: 4px 0 12px;
    }
    .arrow-btn {
      width: 100%;
      border: 1px solid var(--line);
      background: var(--brand-soft);
      color: var(--ink);
      border-radius: 12px;
      padding: 10px 12px;
      font-size: 1.05rem;
      font-weight: 800;
      cursor: pointer;
    }
    .arrow-btn:active { transform: translateY(1px); }
    .power-btn {
      width: 100%;
      border: 0;
      border-radius: 16px;
      font-size: 1.05rem;
      font-weight: 800;
      padding: 14px 12px;
      cursor: pointer;
      transition: 180ms ease;
      color: #ffffff;
      background: var(--off);
      box-shadow: 0 0 0 rgba(0, 0, 0, 0);
    }
    .power-on .power-btn {
      background: var(--good);
      box-shadow: 0 0 24px var(--good-soft), inset 0 0 0 1px rgba(255,255,255,0.28);
    }
    .power-off .power-btn {
      background: var(--off);
      box-shadow: 0 0 18px var(--off-soft), inset 0 0 0 1px rgba(255,255,255,0.16);
    }
    .temp-row {
      margin-top: 14px;
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 12px;
    }
    .panel {
      border: 1px solid var(--line);
      border-radius: 16px;
      padding: 14px;
      background: rgba(255,255,255,0.25);
    }
    body[data-theme="dark"] .panel { background: rgba(2, 6, 23, 0.16); }
    .label {
      color: var(--sub);
      font-size: 0.84rem;
      text-transform: uppercase;
      letter-spacing: 0.08em;
      font-weight: 700;
      margin-bottom: 8px;
    }
    .temp {
      font-size: 2rem;
      font-weight: 800;
      line-height: 1.05;
    }
    .row {
      display: flex;
      gap: 8px;
      align-items: center;
      flex-wrap: wrap;
    }
    input[type="number"] {
      flex: 1;
      min-width: 120px;
      border: 1px solid var(--line);
      background: transparent;
      color: var(--ink);
      border-radius: 10px;
      padding: 10px 12px;
      font-size: 1rem;
      font-weight: 700;
    }
    .primary {
      border: 1px solid transparent;
      background: var(--brand);
      color: #ffffff;
      border-radius: 10px;
      padding: 10px 14px;
      font-size: 0.95rem;
      font-weight: 800;
      cursor: pointer;
    }
    .auto {
      border: 1px solid var(--line);
      background: transparent;
      color: var(--ink);
      border-radius: 10px;
      padding: 10px 14px;
      font-size: 0.95rem;
      font-weight: 800;
      cursor: pointer;
    }
    .auto.on {
      background: var(--brand-soft);
      border-color: var(--brand);
      color: var(--brand);
    }
    .foot {
      margin-top: 12px;
      color: var(--sub);
      font-size: 0.84rem;
    }
    @media (max-width: 800px) {
      body { padding: 12px; }
      .shell { padding: 14px; border-radius: 16px; }
      .cards { grid-template-columns: 1fr; }
      .temp-row { grid-template-columns: 1fr; }
    }
  </style>
</head>
<body data-theme="light">
  <div class="shell">
    <div class="top">
      <div class="title-wrap">
        <h1>One Sixteenth Sleep</h1>
        <div class="sub">Consumer Dashboard</div>
      </div>
      <div class="tools">
        <div id="connStatus" class="status"><span class="dot"></span><span id="connText">Connecting</span></div>
        <button id="themeBtn" class="tool-btn">Dark Mode</button>
      </div>
    </div>

    <div class="cards">
      <div id="powerCard" class="card power-off">
        <h2>Power</h2>
        <div id="powerValue" class="big">OFF</div>
        <button id="powerBtn" class="power-btn">Toggle Power</button>
      </div>
      <div class="card">
        <h2>Fan Speed</h2>
        <div id="fanSpeedValue" class="big">--</div>
        <button id="fanSpeedBtn" class="arrow-btn">▼ Cycle Fan Speed</button>
      </div>
      <div class="card">
        <h2>Fan Cycle</h2>
        <div id="fanCycleValue" class="big">--</div>
        <button id="fanCycleBtn" class="arrow-btn">▼ Cycle Fan Cycle</button>
      </div>
    </div>

    <div class="temp-row">
      <div class="panel">
        <div class="label">Current Water Temperature</div>
        <div id="tempValue" class="temp">--</div>
      </div>
      <div class="panel">
        <div class="label">Target + Auto Mode</div>
        <div class="row">
          <input id="targetInput" type="number" step="0.1" value="20.0" />
          <button id="targetBtn" class="primary">Set Target</button>
        </div>
        <div class="row" style="margin-top: 8px;">
          <button id="autoBtn" class="auto">Auto: OFF</button>
        </div>
      </div>
    </div>

    <div id="foot" class="foot">Waiting for live state…</div>
  </div>

  <script>
    const bodyEl = document.body;
    const themeBtn = document.getElementById('themeBtn');
    const connStatusEl = document.getElementById('connStatus');
    const connTextEl = document.getElementById('connText');
    const powerCardEl = document.getElementById('powerCard');
    const powerValueEl = document.getElementById('powerValue');
    const fanSpeedValueEl = document.getElementById('fanSpeedValue');
    const fanCycleValueEl = document.getElementById('fanCycleValue');
    const tempValueEl = document.getElementById('tempValue');
    const targetInputEl = document.getElementById('targetInput');
    const autoBtnEl = document.getElementById('autoBtn');
    const footEl = document.getElementById('foot');

    function loadTheme() {
      const t = localStorage.getItem('oss_theme') || 'light';
      bodyEl.setAttribute('data-theme', t);
      themeBtn.textContent = t === 'light' ? 'Dark Mode' : 'Light Mode';
    }
    themeBtn.onclick = () => {
      const current = bodyEl.getAttribute('data-theme') || 'light';
      const next = current === 'light' ? 'dark' : 'light';
      bodyEl.setAttribute('data-theme', next);
      localStorage.setItem('oss_theme', next);
      themeBtn.textContent = next === 'light' ? 'Dark Mode' : 'Light Mode';
    };
    loadTheme();

    async function postCmd(payload) {
      const res = await fetch('/api/cmd', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      return res.json();
    }

    document.getElementById('powerBtn').onclick = () => postCmd({ action: 'power_learned' });
    document.getElementById('fanSpeedBtn').onclick = () => postCmd({ action: 'fan_speed_learned' });
    document.getElementById('fanCycleBtn').onclick = () => postCmd({ action: 'fan_cycle_learned' });
    document.getElementById('targetBtn').onclick = () => {
      const target = parseFloat(targetInputEl.value);
      if (!Number.isFinite(target)) return;
      postCmd({ action: 'set_target', target_c: target });
    };
    autoBtnEl.onclick = async () => {
      const isOn = autoBtnEl.classList.contains('on');
      const target = parseFloat(targetInputEl.value);
      if (isOn) {
        await postCmd({ action: 'auto_off' });
      } else {
        if (Number.isFinite(target)) {
          await postCmd({ action: 'auto_on', target_c: target });
        } else {
          await postCmd({ action: 'auto_on' });
        }
      }
    };

    function renderState(s) {
      const connected = !!s.connected;
      connStatusEl.classList.toggle('ok', connected);
      connTextEl.textContent = connected ? 'Connected' : 'Disconnected';

      const p = !!s.power_on;
      powerCardEl.classList.toggle('power-on', p);
      powerCardEl.classList.toggle('power-off', !p);
      powerValueEl.textContent = p ? 'ON' : 'OFF';

      fanSpeedValueEl.textContent = (s.fan_speed ?? '--');
      fanCycleValueEl.textContent = (s.fan_cycle ?? '--');

      if (typeof s.latest_temp_c === 'number') {
        tempValueEl.textContent = `${s.latest_temp_c.toFixed(2)} C`;
      } else {
        tempValueEl.textContent = '--';
      }

      if (document.activeElement !== targetInputEl && typeof s.target_temp_c === 'number') {
        targetInputEl.value = s.target_temp_c.toFixed(1);
      }

      const autoOn = !!s.auto_mode;
      autoBtnEl.classList.toggle('on', autoOn);
      autoBtnEl.textContent = autoOn ? 'Auto: ON' : 'Auto: OFF';
      footEl.textContent = `Status: ${s.display_status || '--'} | Last: ${s.state_reason || '--'} | Updated: ${s.last_update_iso || '--'}`;
    }

    async function tick() {
      try {
        const res = await fetch('/api/state', { cache: 'no-store' });
        const s = await res.json();
        renderState(s);
      } catch (e) {
        connStatusEl.classList.remove('ok');
        connTextEl.textContent = 'Disconnected';
        footEl.textContent = `State fetch error: ${e}`;
      }
    }

    tick();
    setInterval(tick, 1500);
  </script>
</body>
</html>
"""


def make_handler(store: Store):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                body = HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path in ("/consumer", "/consumer.html"):
                body = CONSUMER_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path == "/api/state":
                payload = json.dumps(store.snapshot()).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)
                return

            self.send_response(404)
            self.end_headers()

        def do_POST(self) -> None:
            if self.path != "/api/cmd":
                self.send_response(404)
                self.end_headers()
                return

            try:
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length)
                payload = json.loads(raw.decode("utf-8") if raw else "{}")
            except Exception as exc:
                self._json({"ok": False, "message": f"bad_json: {exc}"}, status=400)
                return

            action = str(payload.get("action", "")).strip().lower()
            if action == "clear_ir_log":
                store.clear_ir_log()
                self._json({"ok": True, "message": "ir_log_cleared"})
                return

            ok, cmd_or_msg = cmd_from_action(payload)
            if not ok:
                self._json({"ok": False, "message": cmd_or_msg}, status=400)
                return

            store.enqueue_cmd(cmd_or_msg)
            self._json({"ok": True, "cmd": cmd_or_msg, "message": "queued"})

        def _json(self, obj: dict[str, Any], status: int = 200) -> None:
            body = json.dumps(obj).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format: str, *args: Any) -> None:
            return

    return Handler


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Live temperature + B10 control dashboard.")
    p.add_argument("--port", help="Serial port (auto-detect if omitted).")
    p.add_argument("--baud", type=int, default=115200, help="Serial baud rate.")
    p.add_argument("--host", default="127.0.0.1", help="HTTP bind host.")
    p.add_argument("--http-port", type=int, default=8088, help="HTTP bind port.")
    p.add_argument("--max-points", type=int, default=1440, help="Chart history points.")
    p.add_argument(
        "--expected-interval",
        type=float,
        default=5.0,
        help="Expected device sample interval in seconds (default 5).",
    )
    p.add_argument(
        "--serial-log",
        default="/tmp/one_sixteenth_sleep_serial.log",
        help="Path to append raw serial lines (default: /tmp/one_sixteenth_sleep_serial.log). Use '' to disable.",
    )
    p.add_argument(
        "--ir-events-log",
        default="/tmp/one_sixteenth_sleep_ir_events.jsonl",
        help="Path to append parsed IR events as JSONL (default: /tmp/one_sixteenth_sleep_ir_events.jsonl). Use '' to disable.",
    )
    return p.parse_args()


def main() -> int:
    args = parse_args()
    serial_log_path = args.serial_log.strip() if isinstance(args.serial_log, str) else None
    ir_events_log_path = args.ir_events_log.strip() if isinstance(args.ir_events_log, str) else None
    store = Store(
        max_points=args.max_points,
        expected_interval_s=args.expected_interval,
        serial_log_path=serial_log_path or None,
        ir_events_log_path=ir_events_log_path or None,
    )
    stop_event = threading.Event()

    t = threading.Thread(
        target=serial_reader,
        kwargs={
            "store": store,
            "stop_event": stop_event,
            "explicit_port": args.port,
            "baud": args.baud,
        },
        daemon=True,
    )
    t.start()

    server = ThreadingHTTPServer((args.host, args.http_port), make_handler(store))
    print(f"Dashboard running: http://{args.host}:{args.http_port}")
    print(f"Consumer dashboard: http://{args.host}:{args.http_port}/consumer")
    print("Press Ctrl+C to stop.")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        server.shutdown()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
