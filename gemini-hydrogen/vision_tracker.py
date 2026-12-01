"""Live Osmo Pocket 3 vision tracker for the 1:36 actuator pointer arm.

Captures frames in a background thread, locates the teal indicator arm around
the actuator pivot center (cx, cy), computes its 0-360 degree visual angle,
and draws a real-time protractor + target/encoder/vision overlay for MJPEG
streaming to the web UI.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import asdict, dataclass
from typing import Any, Optional

import cv2
import numpy as np


@dataclass
class VisionTelemetry:
    camera_connected: bool = False
    camera_index: int = 1
    frame_width: int = 1280
    frame_height: int = 720
    fps: float = 0.0
    detected: bool = False
    visual_deg: Optional[float] = None
    visual_raw_deg: Optional[float] = None
    pivot_x: float = 689.7
    pivot_y: float = 376.7
    cam_zero_offset_deg: float = 5.8
    contour_area: float = 0.0
    show_overlay: bool = True
    error_msg: str = ""


class VisionTracker:
    """Captures Osmo Pocket 3 video and tracks the teal actuator pointer."""

    def __init__(self, config_path: str, camera_index: int = 1) -> None:
        self.config_path = config_path
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.camera_index: int = camera_index
        self.pivot_x: float = 689.7
        self.pivot_y: float = 376.7
        self.cam_zero_offset_deg: float = 5.8
        self.direction: int = -1  # -1 = CW positive from front
        self.show_overlay: bool = True

        self._target_deg: float = 0.0
        self._encoder_deg: float = 0.0
        self._armed: bool = False

        self._smooth_sin: Optional[float] = None
        self._smooth_cos: Optional[float] = None
        self._latest_centroid: Optional[tuple[float, float]] = None
        self._latest_raw_frame: Optional[np.ndarray] = None
        self._latest_jpeg: Optional[bytes] = None
        self._telemetry = VisionTelemetry(camera_index=camera_index)
        self._reopen_requested = threading.Event()

        self._load_config()

    def _load_config(self) -> None:
        if not os.path.exists(self.config_path):
            return
        try:
            with open(self.config_path, "r", encoding="utf-8") as fh:
                cfg = json.load(fh)
            self.camera_index = int(cfg.get("camera_index", 1))
            self.pivot_x = float(cfg.get("cam_cx", 689.7))
            self.pivot_y = float(cfg.get("cam_cy", 376.7))
            self.cam_zero_offset_deg = float(cfg.get("cam_zero_offset_deg", 5.8))
            self.direction = -1 if int(cfg.get("direction", -1)) < 0 else 1
            self.show_overlay = bool(cfg.get("show_overlay", True))
            with self._lock:
                self._telemetry.camera_index = self.camera_index
                self._telemetry.pivot_x = self.pivot_x
                self._telemetry.pivot_y = self.pivot_y
                self._telemetry.cam_zero_offset_deg = self.cam_zero_offset_deg
                self._telemetry.show_overlay = self.show_overlay
        except Exception:
            pass

    def save_config(self) -> None:
        with self._lock:
            cfg: dict[str, Any] = {}
            if os.path.exists(self.config_path):
                try:
                    with open(self.config_path, "r", encoding="utf-8") as fh:
                        cfg = json.load(fh)
                except Exception:
                    cfg = {}
            cfg.update(
                {
                    "camera_index": self.camera_index,
                    "cam_cx": round(self.pivot_x, 2),
                    "cam_cy": round(self.pivot_y, 2),
                    "cam_zero_offset_deg": round(self.cam_zero_offset_deg, 2),
                    "show_overlay": self.show_overlay,
                }
            )
            with open(self.config_path, "w", encoding="utf-8") as fh:
                json.dump(cfg, fh, indent=2)

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, name="vision-loop", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def update_actuator_state(
        self, target_deg: float, encoder_deg: float, armed: bool, direction: int
    ) -> None:
        with self._lock:
            self._target_deg = target_deg
            self._encoder_deg = encoder_deg
            self._armed = armed
            self.direction = -1 if direction < 0 else 1

    def get_telemetry(self) -> dict[str, Any]:
        with self._lock:
            return asdict(self._telemetry)

    def get_latest_jpeg(self) -> Optional[bytes]:
        with self._lock:
            return self._latest_jpeg

    def get_latest_centroid(self) -> Optional[tuple[float, float]]:
        with self._lock:
            return self._latest_centroid

    def set_pivot(self, x: float, y: float) -> None:
        with self._lock:
            self.pivot_x = float(x)
            self.pivot_y = float(y)
            self._smooth_sin = None
            self._smooth_cos = None
            self._telemetry.pivot_x = self.pivot_x
            self._telemetry.pivot_y = self.pivot_y
        self.save_config()

    def set_zero_offset_from_current(self) -> Optional[float]:
        """Set camera 0° reference to match the current raw visual arm angle."""
        with self._lock:
            raw = self._telemetry.visual_raw_deg
            if raw is None:
                return None
            self.cam_zero_offset_deg = raw
            self._smooth_sin = None
            self._smooth_cos = None
            self._telemetry.cam_zero_offset_deg = raw
        self.save_config()
        return raw

    def set_overlay(self, enabled: bool) -> None:
        with self._lock:
            self.show_overlay = bool(enabled)
            self._telemetry.show_overlay = self.show_overlay
        self.save_config()

    def set_camera_index(self, index: int) -> None:
        with self._lock:
            self.camera_index = int(index)
            self._telemetry.camera_index = self.camera_index
            self._reopen_requested.set()
        self.save_config()

    def auto_detect_center(self) -> Optional[tuple[float, float]]:
        """Estimate actuator center from the red 3D-printed cradle + white disk."""
        with self._lock:
            frame = None if self._latest_raw_frame is None else self._latest_raw_frame.copy()
        if frame is None:
            return None

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        r1 = cv2.inRange(hsv, (0, 110, 60), (12, 255, 255))
        r2 = cv2.inRange(hsv, (165, 110, 60), (180, 255, 255))
        red = cv2.bitwise_or(r1, r2)
        ys, xs = np.where(red > 0)
        if len(xs) < 400:
            return None

        x_min, x_max = float(np.percentile(xs, 2)), float(np.percentile(xs, 98))
        y_min, y_max = float(np.percentile(ys, 2)), float(np.percentile(ys, 98))
        cx = 0.5 * (x_min + x_max)
        # Rotor center sits level with the top ears of the red cradle
        cy = y_min - 2.0

        self.set_pivot(cx, cy)
        return cx, cy

    @staticmethod
    def fit_circle_from_points(points: list[tuple[float, float]]) -> Optional[tuple[float, float, float]]:
        """Least-squares circle fit (cx, cy, R) from >= 3 centroid observations."""
        if len(points) < 3:
            return None
        pts = np.asarray(points, dtype=np.float64)
        A = np.column_stack([2.0 * pts[:, 0], 2.0 * pts[:, 1], np.ones(len(pts))])
        b = pts[:, 0] ** 2 + pts[:, 1] ** 2
        sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
        cx, cy, c = sol
        rad_sq = cx * cx + cy * cy + c
        if rad_sq <= 0:
            return None
        return float(cx), float(cy), math.sqrt(rad_sq)

    def _detect_teal_arm(
        self, frame: np.ndarray, cx: float, cy: float
    ) -> tuple[Optional[float], Optional[tuple[float, float]], float, Optional[np.ndarray]]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (80, 100, 55), (110, 255, 255))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_score = -1.0
        for cnt in cnts:
            area = cv2.contourArea(cnt)
            if area < 900:
                continue
            M = cv2.moments(cnt)
            if M["m00"] <= 0:
                continue
            mx = M["m10"] / M["m00"]
            my = M["m01"] / M["m00"]
            dist = math.hypot(mx - cx, my - cy)
            if dist > 320:
                continue
            score = area / (1.0 + 0.005 * dist)
            if score > best_score:
                best_score = score
                best = (area, mx, my, cnt)

        if best is None:
            return None, None, 0.0, None

        area, mx, my, cnt = best
        # Clockwise angle from 12 o'clock: 0° = up (0, -1), 90° = right (+1, 0)
        raw_cw = math.degrees(math.atan2(mx - cx, -(my - cy))) % 360.0
        return raw_cw, (mx, my), float(area), cnt

    def _render_overlay(
        self,
        frame: np.ndarray,
        cx: float,
        cy: float,
        centroid: Optional[tuple[float, float]],
        cnt: Optional[np.ndarray],
        visual_deg: Optional[float],
    ) -> np.ndarray:
        out = frame.copy()
        with self._lock:
            show = self.show_overlay
            target_deg = self._target_deg
            encoder_deg = self._encoder_deg
            armed = self._armed
            direction = self.direction
            zero_off = self.cam_zero_offset_deg

        if not show:
            return out

        pc = (int(round(cx)), int(round(cy)))
        radius = 168

        # Subtle protractor ring
        cv2.circle(out, pc, radius, (200, 215, 230), 1, cv2.LINE_AA)
        cv2.circle(out, pc, radius + 18, (90, 110, 130), 1, cv2.LINE_AA)

        def deg_to_pt(deg_val: float, r: int) -> tuple[int, int]:
            # Convert servo angle into image CW angle from 12 o'clock
            cw_deg = (deg_val if direction < 0 else -deg_val) + zero_off
            rad = math.radians(cw_deg)
            return (
                int(round(cx + r * math.sin(rad))),
                int(round(cy - r * math.cos(rad))),
            )

        for tick in range(0, 360, 15):
            r_in = radius - (12 if tick % 90 == 0 else 6 if tick % 45 == 0 else 3)
            p1 = deg_to_pt(tick, r_in)
            p2 = deg_to_pt(tick, radius)
            col = (255, 255, 255) if tick % 90 == 0 else (150, 170, 190)
            cv2.line(out, p1, p2, col, 2 if tick % 90 == 0 else 1, cv2.LINE_AA)
            if tick % 90 == 0:
                pt = deg_to_pt(tick, radius + 28)
                cv2.putText(
                    out,
                    f"{tick}",
                    (pt[0] - 14, pt[1] + 5),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    (220, 235, 255),
                    1,
                    cv2.LINE_AA,
                )

        # Target needle (amber)
        pt_tgt = deg_to_pt(target_deg, radius - 4)
        cv2.line(out, pc, pt_tgt, (0, 190, 255), 2, cv2.LINE_AA)
        cv2.circle(out, pt_tgt, 6, (0, 190, 255), -1, cv2.LINE_AA)

        # Encoder needle (bright green)
        pt_enc = deg_to_pt(encoder_deg, radius - 22)
        cv2.line(out, pc, pt_enc, (80, 240, 120), 2, cv2.LINE_AA)

        # Detected teal arm contour + centroid ray
        if cnt is not None and centroid is not None:
            cv2.drawContours(out, [cnt], -1, (255, 220, 0), 2, cv2.LINE_AA)
            mc = (int(round(centroid[0])), int(round(centroid[1])))
            cv2.line(out, pc, mc, (255, 255, 0), 3, cv2.LINE_AA)
            cv2.circle(out, mc, 6, (255, 255, 0), -1, cv2.LINE_AA)

        # Pivot center crosshair
        cv2.circle(out, pc, 6, (0, 80, 255), -1, cv2.LINE_AA)
        cv2.circle(out, pc, 10, (255, 255, 255), 1, cv2.LINE_AA)

        # Compact HUD pill at top-left
        hud_bg = out.copy()
        cv2.rectangle(hud_bg, (14, 14), (420, 96), (16, 20, 28), -1)
        cv2.addWeighted(hud_bg, 0.72, out, 0.28, 0, out)
        status_col = (80, 240, 120) if armed else (0, 190, 255)
        cv2.putText(
            out,
            f"OSMO POCKET 3 EYES  |  {'ARMED' if armed else 'IDLE'}",
            (26, 38),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            status_col,
            2,
            cv2.LINE_AA,
        )
        vis_str = f"{visual_deg:6.1f} deg" if visual_deg is not None else "  --.- deg"
        cv2.putText(
            out,
            f"TGT {target_deg:5.1f}  |  ENC {encoder_deg:5.1f}  |  CAM {vis_str}",
            (26, 72),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.56,
            (235, 242, 255),
            1,
            cv2.LINE_AA,
        )
        return out

    def _open_camera(self, index: int) -> Optional[cv2.VideoCapture]:
        cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap.release()
            return None
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def _run_loop(self) -> None:
        cap: Optional[cv2.VideoCapture] = None
        last_fps_t = time.monotonic()
        frames = 0

        while not self._stop_event.is_set():
            if self._reopen_requested.is_set() and cap is not None:
                cap.release()
                cap = None
                self._reopen_requested.clear()

            if cap is None:
                with self._lock:
                    idx = self.camera_index
                cap = self._open_camera(idx)
                if cap is None:
                    with self._lock:
                        self._telemetry.camera_connected = False
                        self._telemetry.error_msg = f"Cannot open camera index {idx}"
                    time.sleep(1.0)
                    continue

            ret, frame = cap.read()
            if not ret or frame is None:
                cap.release()
                cap = None
                with self._lock:
                    self._telemetry.camera_connected = False
                    self._telemetry.error_msg = "Camera frame read failed"
                time.sleep(0.5)
                continue

            h, w = frame.shape[:2]
            with self._lock:
                cx, cy = self.pivot_x, self.pivot_y
                zero_off = self.cam_zero_offset_deg
                direction = self.direction

            raw_cw, centroid, area, cnt = self._detect_teal_arm(frame, cx, cy)
            vis_deg: Optional[float] = None
            if raw_cw is not None:
                rel_cw = (raw_cw - zero_off) % 360.0
                signed_deg = rel_cw if direction < 0 else (-rel_cw) % 360.0
                rad = math.radians(signed_deg)
                alpha = 0.45
                with self._lock:
                    if self._smooth_sin is None:
                        self._smooth_sin = math.sin(rad)
                        self._smooth_cos = math.cos(rad)
                    else:
                        self._smooth_sin = alpha * math.sin(rad) + (1 - alpha) * self._smooth_sin
                        self._smooth_cos = alpha * math.cos(rad) + (1 - alpha) * self._smooth_cos
                    vis_deg = math.degrees(math.atan2(self._smooth_sin, self._smooth_cos)) % 360.0
            else:
                with self._lock:
                    self._smooth_sin = None
                    self._smooth_cos = None

            annotated = self._render_overlay(frame, cx, cy, centroid, cnt, vis_deg)
            ok, buf = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 82])

            frames += 1
            now = time.monotonic()
            fps_val = self._telemetry.fps
            if now - last_fps_t >= 1.0:
                fps_val = frames / (now - last_fps_t)
                frames = 0
                last_fps_t = now

            with self._lock:
                self._latest_raw_frame = frame
                self._latest_centroid = centroid
                if ok:
                    self._latest_jpeg = buf.tobytes()
                self._telemetry.camera_connected = True
                self._telemetry.frame_width = w
                self._telemetry.frame_height = h
                self._telemetry.fps = round(fps_val, 1)
                self._telemetry.detected = raw_cw is not None
                self._telemetry.visual_raw_deg = round(raw_cw, 2) if raw_cw is not None else None
                self._telemetry.visual_deg = round(vis_deg, 2) if vis_deg is not None else None
                self._telemetry.contour_area = round(area, 1)
                self._telemetry.error_msg = ""

        if cap is not None:
            cap.release()
