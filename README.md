# Actuator Servo Control

Private repository containing two versions of the ODrive actuator servo control application:

- [`gemini-hydrogen/`](./gemini-hydrogen) — Flask web UI combining MKS ODrive 3.6 servo control (`odrive_controller.py`) and vision tracking (`vision_tracker.py`). Launch with `start_servo_ui.bat` or `python app.py --host 127.0.0.1 --port 5050 --open` (dependencies in `requirements.txt`).
- [`gpt-astra-6.2/`](./gpt-astra-6.2) — Python `ThreadingHTTPServer` web console (`app.py`, `motor.py`, `index.html`, `app.js`, `camera.js`, `style.css`). Launch with `Start Actuator Console.cmd` or `python app.py --open`.
