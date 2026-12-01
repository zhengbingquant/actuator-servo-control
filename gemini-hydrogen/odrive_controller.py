"""Thread-safe MKS ODrive 3.6 controller using ODrive ASCII serial protocol.

Designed for a 1:36 gearbox + Eagle Power 90KV motor (20 pole pairs,
Kt ≈ 0.09189 Nm/A) with an absolute motor-shaft SPI encoder (AS5047/AS5048,
16384 CPR). Exposes 0° to 360° servo-style positioning with a 50 Hz slew-rate
governor feeding ODrive's filtered position mode (INPUT_MODE_POS_FILTER).
"""

from __future__ import annotations

import json
import os
import threading
import time
from dataclasses import asdict, dataclass
from typing import Any, Callable, Optional

import serial
import serial.tools.list_ports


ODRIVE_VID = 0x1209
ODRIVE_PID = 0x0D32

AXIS_STATE_UNDEFINED = 0
AXIS_STATE_IDLE = 1
AXIS_STATE_CLOSED_LOOP_CONTROL = 8

CONTROL_MODE_POSITION_CONTROL = 3
INPUT_MODE_PASSTHROUGH = 1
INPUT_MODE_POS_FILTER = 3
INPUT_MODE_TRAP_TRAJ = 5

STATE_NAMES = {
    0: "UNDEFINED",
    1: "IDLE",
    2: "STARTUP_SEQUENCE",
    3: "FULL_CALIBRATION_SEQUENCE",
    4: "MOTOR_CALIBRATION",
    6: "ENCODER_INDEX_SEARCH",
    7: "ENCODER_OFFSET_CALIBRATION",
    8: "CLOSED_LOOP_CONTROL",
    9: "LOCKIN_SPIN",
    10: "ENCODER_DIR_FIND",
    11: "HOMING",
}


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def parse_odrive_int(raw: str) -> int:
    """Parse integers returned by ODrive 0.5.1 ASCII protocol (handles '0d')."""
    cleaned = raw.strip().rstrip("dluLU")
    if not cleaned:
        raise ValueError(f"Empty ODrive int response: {raw!r}")
    return int(cleaned, 0)


def parse_odrive_float(raw: str) -> float:
    cleaned = raw.strip()
    if not cleaned:
        raise ValueError(f"Empty ODrive float response: {raw!r}")
    return float(cleaned)


def find_odrive_port(preferred_port: Optional[str] = None) -> Optional[str]:
    """Return the COM port matching ODrive VID:PID (1209:0D32), or preferred."""
    ports = list(serial.tools.list_ports.comports())
    if preferred_port:
        for p in ports:
            if p.device.upper() == preferred_port.upper():
                return p.device
    for p in ports:
        if p.vid == ODRIVE_VID and p.pid == ODRIVE_PID:
            return p.device
    for p in ports:
        desc = (p.description or "").lower()
        if "odrive" in desc or "usb serial device" in desc:
            return p.device
    return None


@dataclass
class ActuatorTelemetry:
    connected: bool = False
    port: str = ""
    serial_number: str = ""
    armed: bool = False
    current_state: int = 0
    state_name: str = "DISCONNECTED"
    vbus_voltage: float = 0.0
    iq_measured: float = 0.0
    output_torque_nm: float = 0.0
    motor_turns: float = 0.0
    motor_vel_turns_s: float = 0.0
    encoder_deg: float = 0.0
    output_vel_deg_s: float = 0.0
    target_deg: float = 0.0
    ramped_deg: float = 0.0
    zero_motor_turns: float = 0.0
    gear_ratio: float = 36.0
    motor_kv: float = 90.0
    torque_constant: float = 0.09189
    direction: int = -1  # -1 = CW positive from front camera view, +1 = CCW
    max_speed_deg_s: float = 90.0
    filter_bandwidth_hz: float = 8.0
    motor_calibrated: bool = False
    encoder_ready: bool = False
    axis_error: int = 0
    motor_error: int = 0
    encoder_error: int = 0
    controller_error: int = 0
    last_error_msg: str = ""
    sweep_active: bool = False
    updated_at: float = 0.0


class ODriveController:
    """Manages MKS ODrive communication and closed-loop 0-360° servo control."""

    def __init__(self, config_path: str) -> None:
        self.config_path = config_path
        self._lock = threading.RLock()
        self._ser: Optional[serial.Serial] = None
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.gear_ratio: float = 36.0
        self.motor_kv: float = 90.0
        self.torque_constant: float = 8.27 / 90.0
        self.direction: int = -1  # -1: CW positive from front camera
        self.max_speed_deg_s: float = 90.0
        self.filter_bandwidth_hz: float = 8.0
        self.preferred_port: str = ""

        self.zero_motor_turns: float = 0.0
        self._zero_initialized: bool = False
        self._last_saved_motor_turns: Optional[float] = None
        self._last_saved_zero_turns: Optional[float] = None

        self._desired_deg: float = 0.0
        self._ramped_deg: float = 0.0
        self._desired_armed: bool = False
        self._pending_actions: list[tuple[str, Any]] = []

        self._sweep_active: bool = False
        self._sweep_dir: int = 1
        self._sweep_pause_until: float = 0.0

        self._telemetry = ActuatorTelemetry()
        self._load_config()

    def _load_config(self) -> None:
        if not os.path.exists(self.config_path):
            return
        try:
            with open(self.config_path, "r", encoding="utf-8") as fh:
                cfg = json.load(fh)
            self.gear_ratio = float(cfg.get("gear_ratio", 36.0))
            self.motor_kv = float(cfg.get("motor_kv", 90.0))
            self.torque_constant = float(
                cfg.get("torque_constant", 8.27 / max(self.motor_kv, 1.0))
            )
            self.direction = -1 if int(cfg.get("direction", -1)) < 0 else 1
            self.max_speed_deg_s = clamp(float(cfg.get("max_speed_deg_s", 90.0)), 5.0, 360.0)
            self.filter_bandwidth_hz = clamp(
                float(cfg.get("filter_bandwidth_hz", 8.0)), 1.0, 30.0
            )
            self.preferred_port = str(cfg.get("preferred_port", ""))
            if "last_motor_turns" in cfg and "zero_motor_turns" in cfg:
                self._last_saved_motor_turns = float(cfg["last_motor_turns"])
                self._last_saved_zero_turns = float(cfg["zero_motor_turns"])
        except Exception:
            pass

    def save_config(self, extra: Optional[dict[str, Any]] = None) -> None:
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
                    "gear_ratio": self.gear_ratio,
                    "motor_kv": self.motor_kv,
                    "torque_constant": round(self.torque_constant, 6),
                    "direction": self.direction,
                    "max_speed_deg_s": self.max_speed_deg_s,
                    "filter_bandwidth_hz": self.filter_bandwidth_hz,
                    "preferred_port": self._telemetry.port or self.preferred_port,
                    "zero_motor_turns": round(self.zero_motor_turns, 6),
                    "last_motor_turns": round(self._telemetry.motor_turns, 6),
                }
            )
            if extra:
                cfg.update(extra)
            with open(self.config_path, "w", encoding="utf-8") as fh:
                json.dump(cfg, fh, indent=2)

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, name="odrive-loop", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        with self._lock:
            if self._ser and self._ser.is_open:
                try:
                    self._write_line("w axis0.requested_state 1")
                except Exception:
                    pass
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None

    def motor_turns_to_deg(self, motor_turns: float) -> float:
        return self.direction * (motor_turns - self.zero_motor_turns) * (360.0 / self.gear_ratio)

    def deg_to_motor_turns(self, deg: float) -> float:
        return self.zero_motor_turns + self.direction * (deg / 360.0) * self.gear_ratio

    # --- Public control API (thread-safe) ---

    def get_telemetry(self) -> dict[str, Any]:
        with self._lock:
            return asdict(self._telemetry)

    def set_target_deg(self, deg: float) -> float:
        clamped = clamp(float(deg), 0.0, 360.0)
        with self._lock:
            self._sweep_active = False
            self._desired_deg = clamped
            self._telemetry.target_deg = clamped
            self._telemetry.sweep_active = False
        return clamped

    def set_armed(self, armed: bool) -> None:
        with self._lock:
            self._sweep_active = False
            self._telemetry.sweep_active = False
            self._pending_actions.append(("arm" if armed else "idle", None))

    def emergency_stop(self) -> None:
        with self._lock:
            self._sweep_active = False
            self._desired_armed = False
            self._telemetry.sweep_active = False
            # Put stop ahead of any other action
            self._pending_actions.insert(0, ("estop", None))

    def set_zero_here(self) -> None:
        with self._lock:
            self._sweep_active = False
            self._telemetry.sweep_active = False
            self._pending_actions.append(("zero_here", None))

    def sync_zero_to_angle(self, current_physical_deg: float) -> None:
        """Align ODrive zero so that current position equals `current_physical_deg`."""
        deg = clamp(float(current_physical_deg), 0.0, 360.0)
        with self._lock:
            self._sweep_active = False
            self._telemetry.sweep_active = False
            self._pending_actions.append(("sync_angle", deg))

    def clear_errors(self) -> None:
        with self._lock:
            self._pending_actions.append(("clear_errors", None))

    def reconnect(self, port: Optional[str] = None) -> None:
        with self._lock:
            if port is not None:
                self.preferred_port = port.strip()
            self._pending_actions.append(("reconnect", port))

    def set_sweep(self, active: bool) -> None:
        with self._lock:
            if active:
                self._sweep_active = True
                self._sweep_dir = 1 if self._desired_deg < 180.0 else -1
                self._sweep_pause_until = 0.0
                if not self._telemetry.armed:
                    self._pending_actions.append(("arm", None))
            else:
                self._sweep_active = False
                self._desired_deg = clamp(self._ramped_deg, 0.0, 360.0)
                self._telemetry.target_deg = self._desired_deg
            self._telemetry.sweep_active = self._sweep_active

    def update_settings(
        self,
        *,
        max_speed_deg_s: Optional[float] = None,
        filter_bandwidth_hz: Optional[float] = None,
        direction: Optional[int] = None,
        gear_ratio: Optional[float] = None,
    ) -> None:
        with self._lock:
            if max_speed_deg_s is not None:
                self.max_speed_deg_s = clamp(float(max_speed_deg_s), 5.0, 360.0)
            if filter_bandwidth_hz is not None:
                self.filter_bandwidth_hz = clamp(float(filter_bandwidth_hz), 1.0, 30.0)
                self._pending_actions.append(("apply_filter_bw", self.filter_bandwidth_hz))
            if direction is not None:
                new_dir = -1 if int(direction) < 0 else 1
                if new_dir != self.direction:
                    # Preserve current physical position's 0° anchor when flipping sign
                    cur_deg = self.motor_turns_to_deg(self._telemetry.motor_turns)
                    self.direction = new_dir
                    if abs(cur_deg) < 1.0:
                        self.zero_motor_turns = self._telemetry.motor_turns
                        self._desired_deg = 0.0
                        self._ramped_deg = 0.0
                    else:
                        new_deg = clamp(-cur_deg % 360.0, 0.0, 360.0)
                        self.zero_motor_turns = (
                            self._telemetry.motor_turns
                            - self.direction * (new_deg / 360.0) * self.gear_ratio
                        )
                        self._desired_deg = new_deg
                        self._ramped_deg = new_deg
            if gear_ratio is not None and float(gear_ratio) > 0:
                self.gear_ratio = float(gear_ratio)
            self._telemetry.direction = self.direction
            self._telemetry.max_speed_deg_s = self.max_speed_deg_s
            self._telemetry.filter_bandwidth_hz = self.filter_bandwidth_hz
            self._telemetry.gear_ratio = self.gear_ratio
            self._telemetry.target_deg = self._desired_deg
        self.save_config()

    # --- Low-level serial helpers (called only from _run_loop or under _lock) ---

    def _write_line(self, cmd: str) -> None:
        if not self._ser or not self._ser.is_open:
            raise serial.SerialException("Serial port not open")
        self._ser.write((cmd + "\n").encode("ascii"))

    def _query_line(self, cmd: str) -> str:
        self._write_line(cmd)
        raw = self._ser.readline()
        if not raw:
            raise TimeoutError(f"Timeout waiting for reply to {cmd!r}")
        return raw.decode("ascii", errors="replace").strip()

    def _connect(self) -> bool:
        port = find_odrive_port(self.preferred_port or None)
        if not port:
            with self._lock:
                self._telemetry.connected = False
                self._telemetry.port = ""
                self._telemetry.state_name = "DISCONNECTED"
                self._telemetry.last_error_msg = "MKS ODrive not detected on USB/COM"
            return False

        try:
            ser = serial.Serial(port, 115200, timeout=0.25, write_timeout=0.25)
            time.sleep(0.08)
            ser.reset_input_buffer()
            self._ser = ser

            # Verify ODrive responds
            ser.write(b"r vbus_voltage\n")
            vbus_str = ser.readline().decode("ascii", errors="replace").strip()
            vbus = parse_odrive_float(vbus_str)

            ser.write(b"f 0\n")
            f_parts = ser.readline().decode("ascii", errors="replace").strip().split()
            pos_est = float(f_parts[0])
            vel_est = float(f_parts[1])

            state = parse_odrive_int(self._query_line("r axis0.current_state"))
            m_cal = parse_odrive_int(self._query_line("r axis0.motor.is_calibrated")) == 1
            e_rdy = parse_odrive_int(self._query_line("r axis0.encoder.is_ready")) == 1
            kt = parse_odrive_float(self._query_line("r axis0.motor.config.torque_constant"))

            ports_info = [p for p in serial.tools.list_ports.comports() if p.device == port]
            ser_num = ports_info[0].serial_number if ports_info and ports_info[0].serial_number else ""

            with self._lock:
                self.torque_constant = kt if kt > 0 else (8.27 / self.motor_kv)
                # Preserve zero offset across software restarts if ODrive wasn't power-cycled
                if not self._zero_initialized:
                    if (
                        self._last_saved_motor_turns is not None
                        and self._last_saved_zero_turns is not None
                        and abs(pos_est - self._last_saved_motor_turns) < 0.25
                    ):
                        self.zero_motor_turns = self._last_saved_zero_turns
                    else:
                        self.zero_motor_turns = pos_est
                    self._zero_initialized = True

                cur_deg = clamp(self.motor_turns_to_deg(pos_est), 0.0, 360.0)
                self._desired_deg = cur_deg
                self._ramped_deg = cur_deg
                self._desired_armed = state == AXIS_STATE_CLOSED_LOOP_CONTROL

                self._telemetry.connected = True
                self._telemetry.port = port
                self._telemetry.serial_number = ser_num
                self._telemetry.vbus_voltage = vbus
                self._telemetry.motor_turns = pos_est
                self._telemetry.motor_vel_turns_s = vel_est
                self._telemetry.encoder_deg = self.motor_turns_to_deg(pos_est)
                self._telemetry.output_vel_deg_s = self.direction * vel_est * (360.0 / self.gear_ratio)
                self._telemetry.target_deg = cur_deg
                self._telemetry.ramped_deg = cur_deg
                self._telemetry.zero_motor_turns = self.zero_motor_turns
                self._telemetry.current_state = state
                self._telemetry.armed = state == AXIS_STATE_CLOSED_LOOP_CONTROL
                self._telemetry.state_name = STATE_NAMES.get(state, f"STATE_{state}")
                self._telemetry.motor_calibrated = m_cal
                self._telemetry.encoder_ready = e_rdy
                self._telemetry.torque_constant = self.torque_constant
                self._telemetry.gear_ratio = self.gear_ratio
                self._telemetry.motor_kv = self.motor_kv
                self._telemetry.direction = self.direction
                self._telemetry.max_speed_deg_s = self.max_speed_deg_s
                self._telemetry.filter_bandwidth_hz = self.filter_bandwidth_hz
                self._telemetry.last_error_msg = ""
                self._telemetry.updated_at = time.time()

            self.save_config()
            return True
        except Exception as exc:
            try:
                if self._ser:
                    self._ser.close()
            except Exception:
                pass
            self._ser = None
            with self._lock:
                self._telemetry.connected = False
                self._telemetry.state_name = "CONNECT_ERROR"
                self._telemetry.last_error_msg = str(exc)
            return False

    def _enter_closed_loop(self) -> None:
        # Read live position first and sync input_pos BEFORE engaging closed loop (zero snap!)
        f_parts = self._query_line("f 0").split()
        pos_est = float(f_parts[0])
        self._write_line("sc")
        self._write_line(f"w axis0.controller.input_pos {pos_est:.6f}")
        self._write_line(f"w axis0.controller.config.control_mode {CONTROL_MODE_POSITION_CONTROL}")
        self._write_line(f"w axis0.controller.config.input_mode {INPUT_MODE_POS_FILTER}")
        self._write_line(
            f"w axis0.controller.config.input_filter_bandwidth {self.filter_bandwidth_hz:.3f}"
        )
        time.sleep(0.02)
        self._write_line(f"w axis0.requested_state {AXIS_STATE_CLOSED_LOOP_CONTROL}")
        time.sleep(0.08)
        state = parse_odrive_int(self._query_line("r axis0.current_state"))
        with self._lock:
            cur_deg = clamp(self.motor_turns_to_deg(pos_est), 0.0, 360.0)
            self._desired_deg = cur_deg
            self._ramped_deg = cur_deg
            self._desired_armed = state == AXIS_STATE_CLOSED_LOOP_CONTROL
            self._telemetry.target_deg = cur_deg
            self._telemetry.ramped_deg = cur_deg
            self._telemetry.current_state = state
            self._telemetry.armed = self._desired_armed
            if not self._desired_armed:
                ax_err = parse_odrive_int(self._query_line("r axis0.error"))
                self._telemetry.axis_error = ax_err
                self._telemetry.last_error_msg = (
                    f"Failed to enter CLOSED_LOOP (state={state}, axis_error={ax_err})"
                )
            else:
                self._telemetry.last_error_msg = ""

    def _process_actions(self) -> None:
        while True:
            with self._lock:
                if not self._pending_actions:
                    return
                action, payload = self._pending_actions.pop(0)

            if action == "reconnect":
                if self._ser:
                    try:
                        self._ser.close()
                    except Exception:
                        pass
                    self._ser = None
                self._connect()
                return
            if not self._ser or not self._ser.is_open:
                continue

            if action == "estop":
                self._write_line(f"w axis0.requested_state {AXIS_STATE_IDLE}")
                f_parts = self._query_line("f 0").split()
                pos_est = float(f_parts[0])
                self._write_line(f"w axis0.controller.input_pos {pos_est:.6f}")
                with self._lock:
                    cur_deg = clamp(self.motor_turns_to_deg(pos_est), 0.0, 360.0)
                    self._desired_armed = False
                    self._desired_deg = cur_deg
                    self._ramped_deg = cur_deg
                    self._telemetry.armed = False
                    self._telemetry.target_deg = cur_deg
                    self._telemetry.ramped_deg = cur_deg
                    self._telemetry.last_error_msg = "E-STOP triggered (motor set to IDLE)"
            elif action == "idle":
                self._write_line(f"w axis0.requested_state {AXIS_STATE_IDLE}")
                with self._lock:
                    self._desired_armed = False
                    self._telemetry.armed = False
            elif action == "arm":
                self._enter_closed_loop()
            elif action == "clear_errors":
                self._write_line("sc")
                with self._lock:
                    self._telemetry.axis_error = 0
                    self._telemetry.motor_error = 0
                    self._telemetry.encoder_error = 0
                    self._telemetry.controller_error = 0
                    self._telemetry.last_error_msg = ""
            elif action == "apply_filter_bw":
                self._write_line(
                    f"w axis0.controller.config.input_filter_bandwidth {float(payload):.3f}"
                )
            elif action == "zero_here":
                f_parts = self._query_line("f 0").split()
                pos_est = float(f_parts[0])
                with self._lock:
                    self.zero_motor_turns = pos_est
                    self._desired_deg = 0.0
                    self._ramped_deg = 0.0
                    self._telemetry.zero_motor_turns = pos_est
                    self._telemetry.encoder_deg = 0.0
                    self._telemetry.target_deg = 0.0
                    self._telemetry.ramped_deg = 0.0
                if self._desired_armed:
                    self._write_line(f"p 0 {pos_est:.6f}")
                self.save_config()
            elif action == "sync_angle":
                phys_deg = float(payload)
                with self._lock:
                    if phys_deg > 345.0 and self._telemetry.encoder_deg < 45.0:
                        phys_deg -= 360.0
                f_parts = self._query_line("f 0").split()
                pos_est = float(f_parts[0])
                clamped_deg = clamp(phys_deg, 0.0, 360.0)
                with self._lock:
                    self.zero_motor_turns = pos_est - self.direction * (phys_deg / 360.0) * self.gear_ratio
                    self._desired_deg = clamped_deg
                    self._ramped_deg = clamped_deg
                    self._telemetry.zero_motor_turns = self.zero_motor_turns
                    self._telemetry.encoder_deg = phys_deg
                    self._telemetry.target_deg = clamped_deg
                    self._telemetry.ramped_deg = clamped_deg
                if self._desired_armed:
                    self._write_line(f"p 0 {pos_est:.6f}")
                self.save_config()

    def _run_loop(self) -> None:
        last_tick = time.monotonic()
        slow_poll_counter = 0

        while not self._stop_event.is_set():
            if not self._ser or not self._ser.is_open:
                self._connect()
                if not self._ser:
                    time.sleep(1.0)
                    continue
                last_tick = time.monotonic()

            try:
                self._process_actions()
                if not self._ser or not self._ser.is_open:
                    continue

                now = time.monotonic()
                dt = clamp(now - last_tick, 0.002, 0.1)
                last_tick = now

                # Fast feedback query (`f 0`)
                f_parts = self._query_line("f 0").split()
                pos_est = float(f_parts[0])
                vel_est = float(f_parts[1])

                with self._lock:
                    if self._sweep_active and self._desired_armed:
                        if now >= self._sweep_pause_until:
                            step = self.max_speed_deg_s * dt * self._sweep_dir
                            nxt = self._desired_deg + step
                            if nxt >= 360.0:
                                nxt = 360.0
                                self._sweep_dir = -1
                                self._sweep_pause_until = now + 0.6
                            elif nxt <= 0.0:
                                nxt = 0.0
                                self._sweep_dir = 1
                                self._sweep_pause_until = now + 0.6
                            self._desired_deg = nxt
                            self._telemetry.target_deg = nxt

                    max_step = self.max_speed_deg_s * dt
                    diff = self._desired_deg - self._ramped_deg
                    if abs(diff) <= max_step:
                        self._ramped_deg = self._desired_deg
                    else:
                        self._ramped_deg += max_step if diff > 0 else -max_step

                    cmd_turns = self.deg_to_motor_turns(self._ramped_deg)
                    send_pos = self._desired_armed

                if send_pos:
                    self._write_line(f"p 0 {cmd_turns:.6f}")

                # Slower telemetry polling (~10 Hz)
                slow_poll_counter += 1
                if slow_poll_counter >= 5:
                    slow_poll_counter = 0
                    vbus = parse_odrive_float(self._query_line("r vbus_voltage"))
                    iq = parse_odrive_float(
                        self._query_line("r axis0.motor.current_control.Iq_measured")
                    )
                    state = parse_odrive_int(self._query_line("r axis0.current_state"))
                    ax_err = parse_odrive_int(self._query_line("r axis0.error"))
                    m_err = parse_odrive_int(self._query_line("r axis0.motor.error"))
                    e_err = parse_odrive_int(self._query_line("r axis0.encoder.error"))
                    c_err = parse_odrive_int(self._query_line("r axis0.controller.error"))

                    with self._lock:
                        self._telemetry.vbus_voltage = vbus
                        self._telemetry.iq_measured = iq
                        self._telemetry.output_torque_nm = (
                            iq * self.torque_constant * self.gear_ratio
                        )
                        self._telemetry.current_state = state
                        self._telemetry.state_name = STATE_NAMES.get(state, f"STATE_{state}")
                        self._telemetry.armed = state == AXIS_STATE_CLOSED_LOOP_CONTROL
                        if self._desired_armed and not self._telemetry.armed:
                            self._desired_armed = False
                            self._sweep_active = False
                            self._telemetry.sweep_active = False
                            if ax_err or m_err or e_err or c_err:
                                self._telemetry.last_error_msg = (
                                    f"Drive fault: axis={ax_err} motor={m_err} enc={e_err} ctrl={c_err}"
                                )
                        self._telemetry.axis_error = ax_err
                        self._telemetry.motor_error = m_err
                        self._telemetry.encoder_error = e_err
                        self._telemetry.controller_error = c_err

                with self._lock:
                    self._telemetry.motor_turns = pos_est
                    self._telemetry.motor_vel_turns_s = vel_est
                    self._telemetry.encoder_deg = self.motor_turns_to_deg(pos_est)
                    self._telemetry.output_vel_deg_s = (
                        self.direction * vel_est * (360.0 / self.gear_ratio)
                    )
                    self._telemetry.ramped_deg = self._ramped_deg
                    self._telemetry.zero_motor_turns = self.zero_motor_turns
                    self._telemetry.updated_at = time.time()

                time.sleep(0.018)
            except Exception as exc:
                try:
                    if self._ser:
                        self._ser.close()
                except Exception:
                    pass
                self._ser = None
                with self._lock:
                    self._telemetry.connected = False
                    self._telemetry.armed = False
                    self._desired_armed = False
                    self._sweep_active = False
                    self._telemetry.sweep_active = False
                    self._telemetry.state_name = "DISCONNECTED"
                    self._telemetry.last_error_msg = f"Serial link lost: {exc}"
                time.sleep(0.5)
