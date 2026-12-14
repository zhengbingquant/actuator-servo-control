# Actuator Servo Control

Repository containing servo control applications for the macro (ODrive 3.6) and micro (ESP32 SimpleFOC) actuators:

- [`gemini-hydrogen/`](./gemini-hydrogen) — Flask web UI combining MKS ODrive 3.6 servo control (`odrive_controller.py`) and vision tracking (`vision_tracker.py`). Launch with `start_servo_ui.bat` or `python app.py --host 127.0.0.1 --port 5050 --open` (dependencies in `requirements.txt`).
- [`gpt-astra-6.2/`](./gpt-astra-6.2) — Python `ThreadingHTTPServer` web console (`app.py`, `motor.py`, `index.html`, `app.js`, `camera.js`, `style.css`). Launch with `Start Actuator Console.cmd` or `python app.py --open`.
- [`micro-actuator/`](./micro-actuator) — Flask web UI + ESP32 SimpleFOC firmware (`micro_actuator_foc.ino`, `simplefoc_controller.py`, `vision_tracker.py`) for the 54.54:1 micro actuator (BE4108 380KV + AS5047P SPI) with Osmo Pocket 3 hub tracking. Launch with `./start_micro_ui.sh` or `python app.py --host 127.0.0.1 --port 5050 --open`.
