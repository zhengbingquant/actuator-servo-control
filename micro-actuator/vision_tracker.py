"""Live Osmo Pocket 3 vision tracker for the 54.54:1 micro actuator.

Captures frames from the connected Osmo Pocket 3 (auto-detected via V4L2 on Linux
or by camera index), locates the rotating output hub via its 6 brass heat-set
inserts (perspective-corrected ellipse + 60-degree phase unwrapping) or an
optional colored marker, and renders a live protractor + target/encoder/vision
HUD for MJPEG streaming to the web UI.
"""

from __future__ import annotations

import glob
import json
import math
import os
import sys
import threading
import time
from dataclasses import asdict, dataclass
from typing import Any, Optional

import cv2
import numpy as np


def find_pocket3_video_index() -> Optional[int]:
    """Return the lowest /dev/videoN index matching DJI Osmo Pocket 3 on Linux."""
    if not sys.platform.startswith("linux"):
        return None
    paths = sorted(glob.glob("/sys/class/video4linux/video*/name"))
    for p in paths:
        try:
            with open(p, "r", encoding="utf-8") as fh:
                name = fh.read().strip().lower()
            if "pocket" in name or "osmo" in name or "dji" in name:
                dev = os.path.basename(os.path.dirname(p))
                if dev.startswith("video") and dev[5:].isdigit():
                    return int(dev[5:])
        except OSError:
            continue
    return None


@dataclass
class VisionTelemetry:
    camera_connected: bool = False
    camera_index: int = -1
    resolved_camera_index: int = 0
    camera_name: str = ""
    frame_width: int = 1280
    frame_height: int = 720
    fps: float = 0.0
    tracker_mode: str = "hub"  # "hub" (6 brass inserts) or "marker" (teal/color marker)
    detected: bool = False
    detected_count: int = 0
    visual_deg: Optional[float] = None
    visual_raw_deg: Optional[float] = None
    pivot_x: float = 600.75
    pivot_y: float = 394.86
    rx: float = 47.27
    ry: float = 62.54
    tilt_deg: float = 85.38
    cam_zero_offset_deg: float = 0.0
    contour_area: float = 0.0
    show_overlay: bool = True
    error_msg: str = ""


class VisionTracker:
    """Captures Osmo Pocket 3 video and tracks micro actuator output rotation."""

    def __init__(self, config_path: str, camera_index: int = -1) -> None:
        self.config_path = config_path
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.camera_index: int = camera_index  # -1 = auto-detect Osmo Pocket 3
        self.tracker_mode: str = "hub"
        self.pivot_x: float = 600.75
        self.pivot_y: float = 394.86
        self.rx: float = 47.27
        self.ry: float = 62.54
        self.tilt_deg: float = 85.38
        self.cam_zero_offset_deg: float = 0.0
        self.direction: int = -1  # -1 = CW positive from front camera view
        self.show_overlay: bool = True

        self._target_deg: float = 0.0
        self._encoder_deg: float = 0.0
        self._armed: bool = False

        self._smooth_sin: Optional[float] = None
        self._smooth_cos: Optional[float] = None
        self._last_phase60: Optional[float] = None
        self._unwrap_raw_deg: Optional[float] = None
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
            self.camera_index = int(cfg.get("camera_index", -1))
            mode = str(cfg.get("tracker_mode", "hub")).lower()
            self.tracker_mode = mode if mode in ("hub", "marker") else "hub"
            self.pivot_x = float(cfg.get("cam_cx", 600.75))
            self.pivot_y = float(cfg.get("cam_cy", 394.86))
            self.rx = max(15.0, float(cfg.get("cam_rx", 47.27)))
            self.ry = max(15.0, float(cfg.get("cam_ry", 62.54)))
            self.tilt_deg = float(cfg.get("cam_tilt_deg", 85.38))
            self.cam_zero_offset_deg = float(cfg.get("cam_zero_offset_deg", 0.0))
            self.direction = -1 if int(cfg.get("direction", -1)) < 0 else 1
            self.show_overlay = bool(cfg.get("show_overlay", True))
            with self._lock:
                self._telemetry.camera_index = self.camera_index
                self._telemetry.tracker_mode = self.tracker_mode
                self._telemetry.pivot_x = self.pivot_x
                self._telemetry.pivot_y = self.pivot_y
                self._telemetry.rx = self.rx
                self._telemetry.ry = self.ry
                self._telemetry.tilt_deg = self.tilt_deg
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
                    "tracker_mode": self.tracker_mode,
                    "cam_cx": round(self.pivot_x, 2),
                    "cam_cy": round(self.pivot_y, 2),
                    "cam_rx": round(self.rx, 2),
                    "cam_ry": round(self.ry, 2),
                    "cam_tilt_deg": round(self.tilt_deg, 2),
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

    def set_pivot(
        self,
        x: float,
        y: float,
        rx: Optional[float] = None,
        ry: Optional[float] = None,
        tilt_deg: Optional[float] = None,
    ) -> None:
        with self._lock:
            self.pivot_x = float(x)
            self.pivot_y = float(y)
            if rx is not None:
                self.rx = max(15.0, float(rx))
            if ry is not None:
                self.ry = max(15.0, float(ry))
            if tilt_deg is not None:
                self.tilt_deg = float(tilt_deg)
            self._reset_filter_state()
            self._telemetry.pivot_x = self.pivot_x
            self._telemetry.pivot_y = self.pivot_y
            self._telemetry.rx = self.rx
            self._telemetry.ry = self.ry
            self._telemetry.tilt_deg = self.tilt_deg
        self.save_config()

    def _reset_filter_state(self) -> None:
        self._smooth_sin = None
        self._smooth_cos = None
        self._last_phase60 = None
        self._unwrap_raw_deg = None

    def set_zero_offset_from_current(self) -> Optional[float]:
        """Set camera 0 deg reference to match the current visual angle."""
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

    def sync_unwrap_to_encoder(self, encoder_deg: float) -> None:
        """Align the unwrapped hub tracker's phase to the current encoder angle."""
        with self._lock:
            if self._last_phase60 is None:
                return
            desired_raw = (
                (encoder_deg if self.direction < 0 else -encoder_deg) + self.cam_zero_offset_deg
            ) % 360.0
            # Keep exact measured phase60 modulo 60, choose nearest 60-deg sector to encoder
            best_raw = self._last_phase60
            best_diff = 999.0
            for k in range(6):
                cand = (self._last_phase60 + k * 60.0) % 360.0
                diff = abs(((cand - desired_raw + 180.0) % 360.0) - 180.0)
                if diff < best_diff:
                    best_diff = diff
                    best_raw = cand
            self._unwrap_raw_deg = best_raw
            self._smooth_sin = None
            self._smooth_cos = None

    def set_overlay(self, enabled: bool) -> None:
        with self._lock:
            self.show_overlay = bool(enabled)
            self._telemetry.show_overlay = self.show_overlay
        self.save_config()

    def set_tracker_mode(self, mode: str) -> None:
        m = mode.lower().strip()
        if m not in ("hub", "marker"):
            return
        with self._lock:
            if m != self.tracker_mode:
                self.tracker_mode = m
                self._telemetry.tracker_mode = m
                self._reset_filter_state()
        self.save_config()

    def set_camera_index(self, index: int) -> None:
        with self._lock:
            self.camera_index = int(index)
            self._telemetry.camera_index = self.camera_index
            self._reopen_requested.set()
        self.save_config()

    # --- Geometry helpers ---

    def _deproject_angle(
        self, px: float, py: float, cx: float, cy: float, rx: float, ry: float, tilt_deg: float
    ) -> tuple[float, float]:
        """Map an image pixel onto the perspective-corrected circular hub plane.

        Returns `(cw_deg_from_12_oclock, normalized_radius)`.
        """
        dx = px - cx
        dy = py - cy
        rad = math.radians(tilt_deg)
        ca, sa = math.cos(rad), math.sin(rad)
        ux = (dx * ca + dy * sa) / max(rx, 1.0)
        vy = (-dx * sa + dy * ca) / max(ry, 1.0)
        gx = ux * ca - vy * sa
        gy = ux * sa + vy * ca
        cw = math.degrees(math.atan2(gx, -gy)) % 360.0
        return cw, math.hypot(ux, vy)

    def _project_point(
        self, cw_deg: float, radius_scale: float, cx: float, cy: float, rx: float, ry: float, tilt_deg: float
    ) -> tuple[int, int]:
        """Project a circular hub angle & normalized radius scale back to image pixels."""
        ang = math.radians(cw_deg)
        gx = radius_scale * math.sin(ang)
        gy = -radius_scale * math.cos(ang)
        rad = math.radians(tilt_deg)
        ca, sa = math.cos(rad), math.sin(rad)
        ux = (gx * ca + gy * sa) * rx
        vy = (-gx * sa + gy * ca) * ry
        dx = ux * ca - vy * sa
        dy = ux * sa + vy * ca
        return int(round(cx + dx)), int(round(cy + dy))

    @staticmethod
    def _find_brass_candidates(frame: np.ndarray) -> list[tuple[float, float, float, np.ndarray]]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (10, 70, 55), (34, 255, 255))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cands: list[tuple[float, float, float, np.ndarray]] = []
        for cnt in cnts:
            area = cv2.contourArea(cnt)
            if not (80.0 <= area <= 650.0):
                continue
            perim = cv2.arcLength(cnt, True)
            if perim <= 0:
                continue
            circularity = (4.0 * math.pi * area) / (perim * perim)
            if circularity < 0.50:
                continue
            _, _, w, h = cv2.boundingRect(cnt)
            if max(w, h) / max(1, min(w, h)) > 2.1:
                continue
            M = cv2.moments(cnt)
            if M["m00"] <= 0:
                continue
            cands.append((M["m10"] / M["m00"], M["m01"] / M["m00"], float(area), cnt))
        return cands

    def auto_detect_center(self) -> Optional[tuple[float, float]]:
        """Auto-detect the micro actuator hub center & perspective ellipse from its 6 brass inserts."""
        with self._lock:
            frame = None if self._latest_raw_frame is None else self._latest_raw_frame.copy()
        if frame is None:
            return None

        cands = self._find_brass_candidates(frame)
        if len(cands) < 4:
            return None

        pts = np.array([(x, y) for x, y, _, _ in cands], dtype=np.float64)
        best_inliers: Optional[np.ndarray] = None
        best_score = -1e9

        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                mid = 0.5 * (pts[i] + pts[j])
                dists = np.linalg.norm(pts - mid, axis=1)
                near = np.where(dists < 95.0)[0]
                if len(near) < 4:
                    continue
                sub = pts[near]
                fit = self.fit_circle_from_points([(float(p[0]), float(p[1])) for p in sub])
                if fit is None:
                    continue
                fcx, fcy, rad = fit
                if not (25.0 <= rad <= 90.0):
                    continue
                res = np.abs(np.linalg.norm(sub - np.array([fcx, fcy]), axis=1) - rad)
                inliers = near[res < 14.0]
                if not (4 <= len(inliers) <= 7):
                    continue
                score = len(inliers) - 0.1 * float(np.mean(res[res < 14.0])) - 0.2 * abs(len(inliers) - 6)
                if score > best_score:
                    best_score = score
                    best_inliers = inliers

        if best_inliers is None:
            return None

        inl_pts = pts[best_inliers].astype(np.float32)
        if len(inl_pts) >= 5:
            (cx, cy), (w_e, h_e), tilt = cv2.fitEllipse(inl_pts)
            rx = max(15.0, 0.5 * float(w_e))
            ry = max(15.0, 0.5 * float(h_e))
            self.set_pivot(float(cx), float(cy), rx=rx, ry=ry, tilt_deg=float(tilt))
            return float(cx), float(cy)

        fit = self.fit_circle_from_points([(float(p[0]), float(p[1])) for p in inl_pts])
        if fit is None:
            return None
        cx, cy, rad = fit
        self.set_pivot(cx, cy, rx=rad, ry=rad, tilt_deg=0.0)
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

    def _detect_hub_inserts(
        self,
        frame: np.ndarray,
        cx: float,
        cy: float,
        rx: float,
        ry: float,
        tilt_deg: float,
    ) -> tuple[
        Optional[float],
        Optional[tuple[float, float]],
        float,
        list[tuple[float, float, np.ndarray]],
    ]:
        """Detect brass inserts around `(cx, cy)` and track continuous unwrapped angle."""
        cands = self._find_brass_candidates(frame)
        ring_hits: list[tuple[float, float, float, float, np.ndarray]] = []
        for x, y, area, cnt in cands:
            cw, norm_r = self._deproject_angle(x, y, cx, cy, rx, ry, tilt_deg)
            if 0.70 <= norm_r <= 1.32:
                ring_hits.append((x, y, area, cw, cnt))

        if len(ring_hits) < 3:
            return None, None, 0.0, []

        # 6-fold vector average -> robust sub-degree phase in [0, 60) deg
        sin_sum = sum(math.sin(math.radians(6.0 * h[3])) for h in ring_hits)
        cos_sum = sum(math.cos(math.radians(6.0 * h[3])) for h in ring_hits)
        if abs(sin_sum) < 1e-6 and abs(cos_sum) < 1e-6:
            return None, None, 0.0, []

        phase60 = (math.degrees(math.atan2(sin_sum, cos_sum)) / 6.0) % 60.0
        with self._lock:
            if self._last_phase60 is None or self._unwrap_raw_deg is None:
                # Pick closest insert to 12 o'clock as initial pointer ray
                best_cw = min((h[3] for h in ring_hits), key=lambda a: min(a, 360.0 - a))
                sector = round(((best_cw - phase60) % 360.0) / 60.0) % 6
                self._unwrap_raw_deg = (phase60 + sector * 60.0) % 360.0
            else:
                delta = ((phase60 - self._last_phase60 + 30.0) % 60.0) - 30.0
                self._unwrap_raw_deg = (self._unwrap_raw_deg + delta) % 360.0
            self._last_phase60 = phase60
            raw_cw = self._unwrap_raw_deg

        # Pick the insert closest to raw_cw as the active tracked centroid
        best_hit = min(
            ring_hits,
            key=lambda h: abs(((h[3] - raw_cw + 180.0) % 360.0) - 180.0),
        )
        total_area = sum(h[2] for h in ring_hits) / len(ring_hits)
        visual_hits = [(h[0], h[1], h[4]) for h in ring_hits]
        return raw_cw, (best_hit[0], best_hit[1]), float(total_area), visual_hits

    def _detect_color_marker(
        self,
        frame: np.ndarray,
        cx: float,
        cy: float,
        rx: float,
        ry: float,
        tilt_deg: float,
    ) -> tuple[Optional[float], Optional[tuple[float, float]], float, Optional[np.ndarray]]:
        """Detect a teal/cyan pointer or marker attached to the micro actuator hub."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (80, 90, 50), (115, 255, 255))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_score = -1.0
        for cnt in cnts:
            area = cv2.contourArea(cnt)
            if area < 200:
                continue
            M = cv2.moments(cnt)
            if M["m00"] <= 0:
                continue
            mx = M["m10"] / M["m00"]
            my = M["m01"] / M["m00"]
            dist = math.hypot(mx - cx, my - cy)
            if dist > 260:
                continue
            score = area / (1.0 + 0.005 * dist)
            if score > best_score:
                best_score = score
                best = (area, mx, my, cnt)

        if best is None:
            return None, None, 0.0, None

        area, mx, my, cnt = best
        raw_cw, _ = self._deproject_angle(mx, my, cx, cy, rx, ry, tilt_deg)
        return raw_cw, (mx, my), float(area), cnt

    def _render_overlay(
        self,
        frame: np.ndarray,
        cx: float,
        cy: float,
        rx: float,
        ry: float,
        tilt_deg: float,
        centroid: Optional[tuple[float, float]],
        hub_hits: list[tuple[float, float, np.ndarray]],
        marker_cnt: Optional[np.ndarray],
        visual_deg: Optional[float],
        mode: str,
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
        ring_scale = 2.05

        def deg_to_pt(deg_val: float, scale: float) -> tuple[int, int]:
            cw_deg = (deg_val if direction < 0 else -deg_val) + zero_off
            return self._project_point(cw_deg, scale, cx, cy, rx, ry, tilt_deg)

        # Perspective-matched protractor ellipses
        cv2.ellipse(
            out,
            pc,
            (int(round(rx * ring_scale)), int(round(ry * ring_scale))),
            tilt_deg,
            0,
            360,
            (200, 215, 230),
            1,
            cv2.LINE_AA,
        )
        cv2.ellipse(
            out,
            pc,
            (int(round(rx * (ring_scale + 0.22))), int(round(ry * (ring_scale + 0.22)))),
            tilt_deg,
            0,
            360,
            (90, 110, 130),
            1,
            cv2.LINE_AA,
        )

        for tick in range(0, 360, 15):
            r_in = ring_scale - (0.16 if tick % 90 == 0 else 0.08 if tick % 45 == 0 else 0.04)
            p1 = deg_to_pt(tick, r_in)
            p2 = deg_to_pt(tick, ring_scale)
            col = (255, 255, 255) if tick % 90 == 0 else (150, 170, 190)
            cv2.line(out, p1, p2, col, 2 if tick % 90 == 0 else 1, cv2.LINE_AA)
            if tick % 90 == 0:
                pt = deg_to_pt(tick, ring_scale + 0.36)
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
        pt_tgt = deg_to_pt(target_deg, ring_scale - 0.05)
        cv2.line(out, pc, pt_tgt, (0, 190, 255), 2, cv2.LINE_AA)
        cv2.circle(out, pt_tgt, 6, (0, 190, 255), -1, cv2.LINE_AA)

        # Encoder needle (bright green)
        pt_enc = deg_to_pt(encoder_deg, ring_scale - 0.28)
        cv2.line(out, pc, pt_enc, (80, 240, 120), 2, cv2.LINE_AA)

        # Tracked visual features
        if mode == "hub" and hub_hits:
            for hx, hy, cnt in hub_hits:
                cv2.drawContours(out, [cnt], -1, (0, 215, 255), 1, cv2.LINE_AA)
                cv2.circle(out, (int(round(hx)), int(round(hy))), 3, (0, 215, 255), -1, cv2.LINE_AA)
        elif marker_cnt is not None:
            cv2.drawContours(out, [marker_cnt], -1, (255, 220, 0), 2, cv2.LINE_AA)

        # Draw live visual camera ray along the actual tracked visual angle
        if visual_deg is not None:
            pt_cam = deg_to_pt(visual_deg, ring_scale - 0.50)
            cv2.line(out, pc, pt_cam, (255, 255, 0), 3, cv2.LINE_AA)
            cv2.circle(out, pt_cam, 6, (255, 255, 0), -1, cv2.LINE_AA)
        elif centroid is not None:
            mc = (int(round(centroid[0])), int(round(centroid[1])))
            cv2.line(out, pc, mc, (255, 255, 0), 3, cv2.LINE_AA)
            cv2.circle(out, mc, 6, (255, 255, 0), -1, cv2.LINE_AA)

        # Pivot center crosshair
        cv2.circle(out, pc, 5, (0, 80, 255), -1, cv2.LINE_AA)
        cv2.circle(out, pc, 9, (255, 255, 255), 1, cv2.LINE_AA)

        # Compact HUD pill at top-left
        hud_bg = out.copy()
        cv2.rectangle(hud_bg, (14, 14), (470, 96), (16, 20, 28), -1)
        cv2.addWeighted(hud_bg, 0.72, out, 0.28, 0, out)
        status_col = (80, 240, 120) if armed else (0, 190, 255)
        mode_tag = f"HUB ({len(hub_hits)})" if mode == "hub" else "MARKER"
        cv2.putText(
            out,
            f"OSMO POCKET 3 EYES  |  {'ARMED' if armed else 'IDLE'}  |  {mode_tag}",
            (26, 38),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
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
            0.54,
            (235, 242, 255),
            1,
            cv2.LINE_AA,
        )
        return out

    def _open_camera(self, index: int) -> tuple[Optional[cv2.VideoCapture], int, str]:
        resolved = index
        name = f"Camera {index}"
        if index < 0:
            detected = find_pocket3_video_index()
            resolved = detected if detected is not None else 2
        if sys.platform.startswith("linux"):
            name_path = f"/sys/class/video4linux/video{resolved}/name"
            if os.path.exists(name_path):
                try:
                    with open(name_path, "r", encoding="utf-8") as fh:
                        name = fh.read().strip()
                except OSError:
                    pass
            cap = cv2.VideoCapture(f"/dev/video{resolved}", cv2.CAP_V4L2)
            if not cap.isOpened() and index < 0:
                cap.release()
                resolved = 0
                cap = cv2.VideoCapture("/dev/video0", cv2.CAP_V4L2)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        else:
            cap = cv2.VideoCapture(resolved, cv2.CAP_DSHOW)

        if not cap.isOpened():
            cap.release()
            return None, resolved, name
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap, resolved, name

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
                cap, resolved_idx, cam_name = self._open_camera(idx)
                if cap is None:
                    with self._lock:
                        self._telemetry.camera_connected = False
                        self._telemetry.resolved_camera_index = resolved_idx
                        self._telemetry.camera_name = cam_name
                        self._telemetry.error_msg = f"Cannot open camera index {resolved_idx}"
                    time.sleep(1.0)
                    continue
                with self._lock:
                    self._telemetry.resolved_camera_index = resolved_idx
                    self._telemetry.camera_name = cam_name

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
                rx, ry, tilt_deg = self.rx, self.ry, self.tilt_deg
                zero_off = self.cam_zero_offset_deg
                direction = self.direction
                mode = self.tracker_mode

            hub_hits: list[tuple[float, float, np.ndarray]] = []
            marker_cnt: Optional[np.ndarray] = None
            if mode == "hub":
                raw_cw, centroid, area, hub_hits = self._detect_hub_inserts(
                    frame, cx, cy, rx, ry, tilt_deg
                )
                det_count = len(hub_hits)
            else:
                raw_cw, centroid, area, marker_cnt = self._detect_color_marker(
                    frame, cx, cy, rx, ry, tilt_deg
                )
                det_count = 1 if raw_cw is not None else 0

            vis_deg: Optional[float] = None
            if raw_cw is not None:
                rel_cw = (raw_cw - zero_off) % 360.0
                signed_deg = rel_cw if direction < 0 else (-rel_cw) % 360.0
                rad = math.radians(signed_deg)
                alpha = 0.5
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

            annotated = self._render_overlay(
                frame, cx, cy, rx, ry, tilt_deg, centroid, hub_hits, marker_cnt, vis_deg, mode
            )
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
                self._telemetry.tracker_mode = mode
                self._telemetry.detected = raw_cw is not None
                self._telemetry.detected_count = det_count
                self._telemetry.visual_raw_deg = round(raw_cw, 2) if raw_cw is not None else None
                self._telemetry.visual_deg = round(vis_deg, 2) if vis_deg is not None else None
                self._telemetry.contour_area = round(area, 1)
                self._telemetry.error_msg = ""

        if cap is not None:
            cap.release()
