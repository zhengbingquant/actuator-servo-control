# Micro Actuator Servo Studio

Flask + OpenCV + ESP32 SimpleFOC web control console for the **Micro Actuator** (`BE4108 380KV`, 11 pole pairs, `7.385²:1` = `54.54:1` two-stage planetary gearbox, `DengFOC AS5047P` SPI encoder) with live **DJI Osmo Pocket 3** visual tracking.

## Verified Hardware Pinout (`5437314A_P888_260708` / `ESP32 FOC 20A`)
- **PWM A / B / C / Enable**: `GPIO 16 / 17 / 5 / 4`
- **Inline Current Sense (INA240, 0.02 Ω shunt, gain 50)**: `GPIO 39 / 36`
- **AS5047P SPI (`P2`)**: `SCK=18`, `MISO=19`, `MOSI=23`, `CS=13`
- **UART (`P1` -> CP2102 `/dev/ttyUSB0`, 115200 baud)**: `GND`, `RXD` (blue TXD), `TXD` (orange RXD), `3V3`

## Files
- `firmware/micro_actuator_foc/micro_actuator_foc.ino` — SimpleFOC Commander (`M`) + Bench (`B`) firmware flashed to the ESP32.
- `firmware/pin_probe/pin_probe.ino` — Read-only hardware pin probe.
- `simplefoc_controller.py` — Thread-safe SimpleFOC serial controller with `54.538225:1` gearbox math and 50 Hz slew governor.
- `vision_tracker.py` — Osmo Pocket 3 V4L2 MJPG capture, automatic 6-brass-insert hub ellipse fitting, 60° phase unwrapping, and protractor HUD.
- `app.py` & `templates/index.html` — Flask web studio (`http://127.0.0.1:5050`).

## Run
```bash
./start_micro_ui.sh
```
Or manually:
```bash
.venv/bin/python app.py --host 127.0.0.1 --port 5050 --open
```

## Tests
```bash
.venv/bin/pytest -v tests/test_micro_actuator.py
```
