# One Sixteenth Sleep Software

## Files
- `one_sixteenth_sleep_controller.ino`: ESP32 firmware for sensor + IR control loop.
- `one_sixteenth_sleep_esp32c3_controller.ino`: ESP32-C3 firmware with Flipper B10 codes + serial command API + auto mode.
- `one_sixteenth_sleep_esp8266.ino`: ESP8266 firmware for your current parts (ESP8266 IR board).
- `one_night_temp_logger_esp32c3.ino`: ESP32-C3 one-minute overnight temperature logger.
- `tools/flipper_ir_to_arduino.py`: Converts Flipper `.ir` raw data lines into Arduino arrays.
- `tools/pull_flipper_ir.py`: Pulls `.ir` files directly from Flipper storage over USB serial CLI.
- `tools/log_temp_serial.py`: Logs serial output to a local CSV file.
- `tools/quick_sensor_check.py`: Fast YES/NO sensor health check (auto-detects ESP32 port).
- `tools/temp_live_dashboard.py`: Local live dashboard (temp, state cards, manual controls, auto target controls).

## Flipper IR pull (USB)
1. Find Flipper serial port (example):
   - `ls /dev/cu.usbmodemflip_*`
2. Pull your remote file from Flipper:
   - `.venv/bin/python tools/pull_flipper_ir.py --port /dev/cu.usbmodemflip_Avalat1 --source /ext/infrared/Remote.ir --out ../ir/Remote.ir`

## B10 control firmware (ESP32-C3)
1. Flash:
   - `one_sixteenth_sleep_esp32c3_controller.ino`
   - Recommended CLI command (keeps USB serial logs alive on C3):
     - `arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc ./one_sixteenth_sleep_esp32c3_controller`
     - `arduino-cli upload -p /dev/cu.usbmodem101 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc ./one_sixteenth_sleep_esp32c3_controller`
2. Wire:
   - DS18B20 data -> `GPIO4`
   - KY-005 IR TX signal -> `GPIO0`
   - KY-022 IR RX signal (optional debug) -> `GPIO2`
3. Command API examples over serial:
   - `CMD,POWER_TOGGLE`
   - `CMD,FAN_SPEED_STEP`
   - `CMD,FAN_CYCLE_STEP`
   - `CMD,SET_FAN_SPEED,3`
   - `CMD,SET_FAN_CYCLE,2`
   - `CMD,SET_STATE,1,3,3` (sync model only, no IR send)
   - `CMD,TARGET,20.0`
   - `CMD,AUTO,ON,20.0`
   - `CMD,AUTO,OFF`
   - `CMD,IRRX_PROBE,1000` (raw RX pin edge probe; useful to diagnose KY-022 wiring)

If you're building with your current ESP8266 board, flash:
- `one_sixteenth_sleep_esp8266.ino`

## Tonight: one-night logger flow
1. Flash:
   - `one_night_temp_logger_esp32c3.ino`
2. Keep ESP32 connected to laptop over USB-C.
3. Install pyserial:
   - `python3 -m pip install pyserial`
4. Find serial port:
   - `ls /dev/tty.usb*`
5. Start logger:
   - `python3 tools/log_temp_serial.py --port /dev/tty.usbmodemXXXX`

## Fast check command
- From `software/`:
  - `.venv/bin/python tools/quick_sensor_check.py --timeout 8`
- Output examples:
  - `YES port=/dev/cu.usbmodem101 detail=LOG,0,510,21.812`
  - `NO port=/dev/cu.usbmodem101 detail=# sensor_not_found on candidate pins`

## ESP IR regression check (Flipper capture)
- This verifies the ESP is transmitting the exact Flipper-captured NECext codes.
- Pre-reqs:
  - Dashboard is running and connected to ESP (`http://127.0.0.1:8088`).
  - Flipper is connected over USB.
- Run:
  - `.venv/bin/python tools/verify_esp_ir_with_flipper.py`
- Expected:
  - `RESULT: PASS (3 actions)`

## IR lab environment (bidirectional)
- Full lab check:
  - `.venv/bin/python tools/ir_lab_check.py --esp-port /dev/cu.usbmodem101 --flipper-port /dev/cu.usbmodemflip_Avalat1`
- Quick ESP RX electrical health:
  - `.venv/bin/python tools/ir_rx_pin_health.py --port /dev/cu.usbmodem101 --probe-ms 1200`

Interpretation:
- `stuck LOW`: receiver data line is shorted low (most often wrong KY-022 pinout/orientation or OUT/GND swapped).
- `stuck HIGH`: no signal path (wrong data pin, no power, bad range/orientation, or dead module).
- `edges>0`: raw signal activity is reaching ESP pin; decode issues are software/timing/protocol-level.

## Live dashboard
- From `software/`:
  - `.venv/bin/python tools/temp_live_dashboard.py --port /dev/cu.usbmodem101 --http-port 8088`
- Open in browser:
  - `http://127.0.0.1:8088`
- Dashboard now includes:
  - live temperature chart
  - power/fan speed/fan cycle buttons
  - current modeled state cards
  - auto target setpoint controls

## Notes
- The control loop is intentionally conservative at first.
- If your B10 remote only has cycle buttons (not direct level set buttons), the firmware uses an assumed state model.
- Re-sync assumed state anytime you manually press the original remote.
