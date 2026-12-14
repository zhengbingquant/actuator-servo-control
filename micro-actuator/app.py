"""Flask server uniting ESP32 SimpleFOC micro actuator control and Osmo Pocket 3 vision."""

from __future__ import annotations

import argparse
import atexit
import http.client
import os
import socket
import threading
import time
import webbrowser
from typing import Any

from flask import Flask, Response, jsonify, render_template, request

from simplefoc_controller import SimpleFOCController
from vision_tracker import VisionTracker

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(BASE_DIR, "actuator_config.json")

app = Flask(__name__, template_folder=os.path.join(BASE_DIR, "templates"))
app.config["TEMPLATES_AUTO_RELOAD"] = True

controller = SimpleFOCController(CONFIG_PATH)
vision = VisionTracker(CONFIG_PATH, camera_index=-1)

_calibration_lock = threading.Lock()
_calibration_status: dict[str, Any] = {
    "active": False,
    "message": "",
    "progress": 0,
}


def _sync_vision_loop() -> None:
    """Continuously feed SimpleFOC state into VisionTracker for live HUD overlay."""
    while True:
        tel = controller.get_telemetry()
        vision.update_actuator_state(
            target_deg=float(tel["target_deg"]),
            encoder_deg=float(tel["encoder_deg"]),
            armed=bool(tel["armed"]),
            direction=int(tel["direction"]),
        )
        time.sleep(0.03)


def _run_3pt_vision_calibration() -> None:
    """Gently move across 3 angles, fit rotation pivot (cx, cy), and return."""
    with _calibration_lock:
        _calibration_status.update(
            {"active": True, "message": "Arming micro actuator for 3-point vision calibration...", "progress": 10}
        )
    try:
        tel = controller.get_telemetry()
        if not tel["connected"]:
            raise RuntimeError("ESP32 SimpleFOC controller not connected")
        if not vision.get_telemetry()["camera_connected"]:
            raise RuntimeError("Osmo Pocket 3 camera not connected")

        start_deg = float(tel["encoder_deg"])
        if start_deg <= 180.0:
            test_angles = [max(0.0, start_deg), min(360.0, start_deg + 45.0), min(360.0, start_deg + 90.0)]
        else:
            test_angles = [min(360.0, start_deg), max(0.0, start_deg - 45.0), max(0.0, start_deg - 90.0)]

        if not tel["armed"]:
            controller.set_armed(True)
            for _ in range(30):
                time.sleep(0.1)
                if controller.get_telemetry()["armed"]:
                    break
            if not controller.get_telemetry()["armed"]:
                raise RuntimeError("Failed to enable SimpleFOC closed-loop control")

        centroids: list[tuple[float, float]] = []
        for idx, ang in enumerate(test_angles):
            with _calibration_lock:
                _calibration_status.update(
                    {
                        "message": f"Sampling pose {idx + 1}/3 ({ang:.0f} deg)...",
                        "progress": 20 + idx * 25,
                    }
                )
            controller.set_target_deg(ang)
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                t_now = controller.get_telemetry()
                if abs(float(t_now["encoder_deg"]) - ang) < 1.5 and abs(float(t_now["output_vel_deg_s"])) < 3.0:
                    break
                time.sleep(0.05)
            time.sleep(0.25)
            c = vision.get_latest_centroid()
            if c is None:
                raise RuntimeError(f"Hub target not visible at {ang:.0f} deg")
            centroids.append(c)

        fit = VisionTracker.fit_circle_from_points(centroids)
        if fit is None:
            raise RuntimeError("Circle fit failed — check micro actuator hub visibility")
        cx, cy, radius = fit
        vision.set_pivot(cx, cy)

        controller.set_target_deg(max(0.0, min(360.0, start_deg)))
        with _calibration_lock:
            _calibration_status.update(
                {
                    "active": False,
                    "message": f"Calibrated pivot ({cx:.1f}, {cy:.1f}), R={radius:.1f}px",
                    "progress": 100,
                }
            )
    except Exception as exc:
        with _calibration_lock:
            _calibration_status.update(
                {"active": False, "message": f"Calibration failed: {exc}", "progress": 0}
            )


@app.route("/")
def index() -> str:
    return render_template("index.html")


@app.route("/api/state")
def api_state():
    tel = controller.get_telemetry()
    vis = vision.get_telemetry()
    with _calibration_lock:
        cal = dict(_calibration_status)
    return jsonify({"actuator": tel, "vision": vis, "calibration": cal})


@app.route("/api/target", methods=["POST"])
def api_target():
    data = request.get_json(silent=True) or {}
    if "deg" not in data:
        return jsonify({"error": "Missing 'deg'"}), 400
    clamped = controller.set_target_deg(float(data["deg"]))
    return jsonify({"ok": True, "target_deg": clamped})


@app.route("/api/enable", methods=["POST"])
def api_enable():
    controller.set_armed(True)
    return jsonify({"ok": True})


@app.route("/api/idle", methods=["POST"])
def api_idle():
    controller.set_armed(False)
    return jsonify({"ok": True})


@app.route("/api/estop", methods=["POST"])
def api_estop():
    controller.emergency_stop()
    return jsonify({"ok": True})


@app.route("/api/zero", methods=["POST"])
def api_zero():
    controller.set_zero_here()
    return jsonify({"ok": True})


@app.route("/api/sync_camera", methods=["POST"])
def api_sync_camera():
    vis = vision.get_telemetry()
    if vis["visual_deg"] is None:
        return jsonify({"ok": False, "error": "Actuator hub/marker not detected by camera"}), 400
    controller.sync_zero_to_angle(float(vis["visual_deg"]))
    return jsonify({"ok": True, "synced_deg": vis["visual_deg"]})


@app.route("/api/camera_zero_here", methods=["POST"])
def api_camera_zero_here():
    raw = vision.set_zero_offset_from_current()
    if raw is None:
        return jsonify({"ok": False, "error": "Actuator hub/marker not detected by camera"}), 400
    return jsonify({"ok": True, "cam_zero_offset_deg": raw})


@app.route("/api/camera_pivot", methods=["POST"])
def api_camera_pivot():
    data = request.get_json(silent=True) or {}
    if data.get("auto"):
        res = vision.auto_detect_center()
        if res is None:
            return jsonify({"ok": False, "error": "Could not auto-detect brass inserts on micro actuator hub"}), 400
        return jsonify({"ok": True, "cx": res[0], "cy": res[1]})
    if "x" in data and "y" in data:
        vision.set_pivot(float(data["x"]), float(data["y"]))
        return jsonify({"ok": True, "cx": float(data["x"]), "cy": float(data["y"])})
    return jsonify({"error": "Provide 'x'/'y' or 'auto': true"}), 400


@app.route("/api/calibrate_vision", methods=["POST"])
def api_calibrate_vision():
    with _calibration_lock:
        if _calibration_status["active"]:
            return jsonify({"ok": False, "error": "Calibration already in progress"}), 409
    threading.Thread(target=_run_3pt_vision_calibration, daemon=True).start()
    return jsonify({"ok": True})


@app.route("/api/clear_errors", methods=["POST"])
def api_clear_errors():
    controller.clear_errors()
    return jsonify({"ok": True})


@app.route("/api/align_motor", methods=["POST"])
def api_align_motor():
    controller.align_motor()
    return jsonify({"ok": True})


@app.route("/api/reconnect", methods=["POST"])
def api_reconnect():
    data = request.get_json(silent=True) or {}
    controller.reconnect(data.get("port"))
    return jsonify({"ok": True})


@app.route("/api/sweep", methods=["POST"])
def api_sweep():
    data = request.get_json(silent=True) or {}
    controller.set_sweep(bool(data.get("active", False)))
    return jsonify({"ok": True})


@app.route("/api/settings", methods=["POST"])
def api_settings():
    data = request.get_json(silent=True) or {}
    controller.update_settings(
        max_speed_deg_s=data.get("max_speed_deg_s"),
        filter_bandwidth_hz=data.get("filter_bandwidth_hz"),
        current_limit_a=data.get("current_limit_a"),
        direction=data.get("direction"),
        gear_ratio=data.get("gear_ratio"),
    )
    if "show_overlay" in data:
        vision.set_overlay(bool(data["show_overlay"]))
    if "tracker_mode" in data:
        vision.set_tracker_mode(str(data["tracker_mode"]))
    if "camera_index" in data:
        vision.set_camera_index(int(data["camera_index"]))
    return jsonify({"ok": True})


@app.route("/video_feed")
def video_feed():
    def generate():
        while True:
            jpeg = vision.get_latest_jpeg()
            if jpeg is not None:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
                )
            time.sleep(0.033)

    return Response(generate(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/snapshot.jpg")
def snapshot_jpg():
    jpeg = vision.get_latest_jpeg()
    if jpeg is None:
        return Response(status=503)
    return Response(jpeg, mimetype="image/jpeg")


def start_services() -> None:
    controller.start()
    vision.start()
    threading.Thread(target=_sync_vision_loop, name="vision-sync", daemon=True).start()


def stop_services() -> None:
    controller.stop()
    vision.stop()


atexit.register(stop_services)


def _port_in_use(host: str, port: int) -> bool:
    try:
        conn = http.client.HTTPConnection(host, port, timeout=1.0)
        conn.request("GET", "/api/state")
        resp = conn.getresponse()
        body = resp.read(256)
        conn.close()
        return resp.status == 200 and b"actuator" in body
    except OSError:
        return False


def main() -> None:
    parser = argparse.ArgumentParser(description="ESP32 SimpleFOC + Osmo Pocket 3 Micro Actuator UI")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5050)
    parser.add_argument("--open", action="store_true", help="Open browser automatically")
    args = parser.parse_args()

    url = f"http://{args.host}:{args.port}"
    if _port_in_use(args.host, args.port):
        print(f"Micro Actuator Servo Studio is already running at {url}")
        if args.open:
            webbrowser.open(url)
        return

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        if probe.connect_ex((args.host, args.port)) == 0:
            raise SystemExit(f"Port {args.port} on {args.host} is already in use by another app.")

    start_services()
    if args.open:
        threading.Timer(1.2, lambda: webbrowser.open(url)).start()

    app.run(host=args.host, port=args.port, debug=False, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()
