"""Thread-safe ESP32 SimpleFOC controller using Commander + Bench serial protocol.

Designed for the Island Machines micro actuator: a 7.385^2:1 (54.538225:1)
two-stage planetary gearbox + BE4108 380KV motor (11 pole pairs, Kt_out ≈ 1.36 Nm/A)
with an AS5047P 14-bit SPI magnetic encoder on the motor shaft. Exposes
0° to 360° servo-style positioning with a 50 Hz slew-rate governor feeding
SimpleFOC's closed-loop position mode.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import Any, Optional

import serial
import serial.tools.list_ports


TWO_PI = 2.0 * math.pi
DEFAULT_GEAR_RATIO = 7.385 * 7.385  # 54.538225:1 two-stage planetary gearbox

# USB-to-TTL / ESP32 USB vendor IDs
SERIAL_ADAPTER_VIDS = {
    0x10C4,  # Silicon Labs CP210x
    0x1A86,  # WCH CH340/CH343
    0x0403,  # FTDI
    0x303A,  # Espressif USB JTAG/Serial
    0x067B,  # Prolific PL2303
}

FAULT_NAMES = {
    0x01: "WATCHDOG_EXPIRED",
    0x02: "OVER_TEMPERATURE",
    0x04: "UNDER_VOLTAGE",
    0x08: "OVER_VOLTAGE",
    0x10: "OVER_CURRENT",
    0x20: "START_UP_FAILED",
    0x40: "OVERSPEED",
}

MOTOR_STATUS_NAMES = {
    0: "NOT_STARTED",
    1: "STARTING",
    2: "NOT_CALIBRATED",
    3: "CALIBRATING",
    4: "READY",
    8: "ERROR",
    14: "CALIBRATION_FAILED",
    15: "STARTUP_FAILED",
}


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def parse_number(text: str) -> Optional[float]:
    t = text.strip().lower()
    if not t or t == "err":
        return None
    if t in ("nan", "ovf"):
        return math.nan
    if t in ("inf", "+inf"):
        return math.inf
    if t == "-inf":
        return -math.inf
    try:
        return float(t)
    except ValueError:
        return None


def parse_numbers(text: str, separator: str = ";") -> Optional[list[float]]:
    parts = [parse_number(p) for p in text.split(separator)]
    if not parts or any(v is None for v in parts):
        return None
    return [float(v) for v in parts]  # type: ignore[arg-type]


def parse_bench_info(text: str) -> dict[str, str]:
    info: dict[str, str] = {}
    for part in text.split(";"):
        key, sep, val = part.partition("=")
        if sep and key.strip():
            info[key.strip()] = val.strip()
    return info


def decode_fault_bits(mask: int) -> list[str]:
    return [name for bit, name in FAULT_NAMES.items() if mask & bit]


def reply_prefix(command: str) -> str:
    head = command[:1]
    if head in ("@", "#", "?", ""):
        return head
    rest = command[1:]
    if not rest or rest[0].isdigit() or rest[0] in "+-":
        return head
    prefix = head + rest[0]
    if len(rest) > 1 and "A" <= rest[1] <= "Z":
        prefix += rest[1]
    return prefix


def find_simplefoc_port(preferred_port: Optional[str] = None) -> Optional[str]:
    """Return the serial port matching preferred_port or a USB-TTL/ESP32 adapter."""
    ports = list(serial.tools.list_ports.comports())
    if preferred_port:
        for p in ports:
            if p.device == preferred_port or p.device.upper() == preferred_port.upper():
                return p.device
    for p in ports:
        if p.vid in SERIAL_ADAPTER_VIDS:
            return p.device
    for p in ports:
        desc = (p.description or "").lower()
        if any(tok in desc for tok in ("cp210", "ch340", "ftdi", "uart", "esp32", "usb serial")):
            return p.device
    return None


@dataclass
class MicroActuatorTelemetry:
    connected: bool = False
    port: str = ""
    board: str = "ESP32 SimpleFOC"
    firmware: str = ""
    serial_number: str = ""
    armed: bool = False
    motor_status: int = 0
    state_name: str = "DISCONNECTED"
    vbus_voltage: float = 0.0
    driver_temp_c: Optional[float] = None
    iq_measured: float = 0.0
    iq_setpoint: float = 0.0
    output_torque_nm: float = 0.0
    motor_rad: float = 0.0
    motor_turns: float = 0.0
    motor_vel_rad_s: float = 0.0
    motor_vel_turns_s: float = 0.0
    encoder_deg: float = 0.0
    output_vel_deg_s: float = 0.0
    target_deg: float = 0.0
    ramped_deg: float = 0.0
    zero_motor_rad: float = 0.0
    gear_ratio: float = DEFAULT_GEAR_RATIO
    motor_kv: float = 380.0
    pole_pairs: int = 11
    torque_constant: float = 0.024937  # Nm/A at motor shaft (1.36 Nm/A at output)
    direction: int = -1  # -1 = CW positive from front camera view, +1 = CCW
    motor_polarity: int = -1  # -1 on micro actuator (+rad = CW in camera view)
    max_speed_deg_s: float = 90.0
    filter_bandwidth_hz: float = 12.0
    current_limit_a: float = 2.5
    max_current_a: float = 2.97
    motor_calibrated: bool = False
    encoder_ready: bool = False
    fault_mask: int = 0
    faults: list[str] = field(default_factory=list)
    last_error_msg: str = ""
    sweep_active: bool = False
    updated_at: float = 0.0


class SimpleFOCController:
    """Manages ESP32 SimpleFOC communication and closed-loop 0-360° servo control."""

    def __init__(self, config_path: str) -> None:
        self.config_path = config_path
        self._lock = threading.RLock()
        self._ser: Optional[serial.Serial] = None
        self._rx_buf = bytearray()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.gear_ratio: float = DEFAULT_GEAR_RATIO
        self.motor_kv: float = 380.0
        self.pole_pairs: int = 11
        self.torque_constant: float = 1.36 / DEFAULT_GEAR_RATIO
        self.direction: int = -1
        self.motor_polarity: int = -1  # +motor_rad is CW in Pocket 3 view -> -direction * motor_polarity = +1 for CW
        self.max_speed_deg_s: float = 90.0
        self.filter_bandwidth_hz: float = 12.0
        self.current_limit_a: float = 2.5
        self.preferred_port: str = "/dev/ttyUSB0"
        self.baud_rate: int = 115200

        self._has_bench: bool = False
        self._max_hw_current_a: float = 3.0

        self.zero_motor_rad: float = 0.0
        self._zero_initialized: bool = False
        self._last_saved_motor_rad: Optional[float] = None
        self._last_saved_zero_rad: Optional[float] = None

        self._desired_deg: float = 0.0
        self._ramped_deg: float = 0.0
        self._desired_armed: bool = False
        self._pending_actions: list[tuple[str, Any]] = []

        self._sweep_active: bool = False
        self._sweep_dir: int = 1
        self._sweep_pause_until: float = 0.0

        self._telemetry = MicroActuatorTelemetry()
        self._load_config()

    def _load_config(self) -> None:
        if not os.path.exists(self.config_path):
            return
        try:
            with open(self.config_path, "r", encoding="utf-8") as fh:
                cfg = json.load(fh)
            self.gear_ratio = max(1.0, float(cfg.get("gear_ratio", DEFAULT_GEAR_RATIO)))
            self.motor_kv = float(cfg.get("motor_kv", 380.0))
            self.pole_pairs = int(cfg.get("pole_pairs", 11))
            self.torque_constant = float(
                cfg.get("torque_constant", 1.36 / max(self.gear_ratio, 1.0))
            )
            self.direction = -1 if int(cfg.get("direction", -1)) < 0 else 1
            self.motor_polarity = -1 if int(cfg.get("motor_polarity", -1)) < 0 else 1
            self.max_speed_deg_s = clamp(float(cfg.get("max_speed_deg_s", 90.0)), 5.0, 360.0)
            self.filter_bandwidth_hz = clamp(float(cfg.get("filter_bandwidth_hz", 12.0)), 1.0, 40.0)
            self.current_limit_a = clamp(float(cfg.get("current_limit_a", 2.5)), 0.2, 15.0)
            self.preferred_port = str(cfg.get("preferred_port", "/dev/ttyUSB0"))
            self.baud_rate = int(cfg.get("baud_rate", 115200))
            if "last_motor_rad" in cfg and "zero_motor_rad" in cfg:
                self._last_saved_motor_rad = float(cfg["last_motor_rad"])
                self._last_saved_zero_rad = float(cfg["zero_motor_rad"])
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
                    "gear_ratio": round(self.gear_ratio, 6),
                    "motor_kv": self.motor_kv,
                    "pole_pairs": self.pole_pairs,
                    "torque_constant": round(self.torque_constant, 6),
                    "direction": self.direction,
                    "motor_polarity": self.motor_polarity,
                    "max_speed_deg_s": self.max_speed_deg_s,
                    "filter_bandwidth_hz": self.filter_bandwidth_hz,
                    "current_limit_a": self.current_limit_a,
                    "preferred_port": self._telemetry.port or self.preferred_port,
                    "baud_rate": self.baud_rate,
                    "zero_motor_rad": round(self.zero_motor_rad, 6),
                    "last_motor_rad": round(self._telemetry.motor_rad, 6),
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
        self._thread = threading.Thread(target=self._run_loop, name="simplefoc-loop", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        with self._lock:
            if self._ser and self._ser.is_open:
                try:
                    self._write_raw("ME0\nBW0\n")
                except Exception:
                    pass
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None

    def motor_rad_to_deg(self, motor_rad: float) -> float:
        eff = self.direction * self.motor_polarity
        return eff * (motor_rad - self.zero_motor_rad) * (180.0 / math.pi) / self.gear_ratio

    def deg_to_motor_rad(self, deg: float) -> float:
        eff = self.direction * self.motor_polarity
        return self.zero_motor_rad + eff * (deg * math.pi / 180.0) * self.gear_ratio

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
            self._pending_actions.insert(0, ("estop", None))

    def set_zero_here(self) -> None:
        with self._lock:
            self._sweep_active = False
            self._telemetry.sweep_active = False
            self._pending_actions.append(("zero_here", None))

    def sync_zero_to_angle(self, current_physical_deg: float) -> None:
        deg = clamp(float(current_physical_deg), 0.0, 360.0)
        with self._lock:
            self._sweep_active = False
            self._telemetry.sweep_active = False
            self._pending_actions.append(("sync_angle", deg))

    def clear_errors(self) -> None:
        with self._lock:
            self._pending_actions.append(("clear_errors", None))

    def align_motor(self) -> None:
        with self._lock:
            self._sweep_active = False
            self._desired_armed = False
            self._telemetry.sweep_active = False
            self._pending_actions.append(("align_motor", None))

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
        current_limit_a: Optional[float] = None,
        direction: Optional[int] = None,
        gear_ratio: Optional[float] = None,
    ) -> None:
        with self._lock:
            if max_speed_deg_s is not None:
                self.max_speed_deg_s = clamp(float(max_speed_deg_s), 5.0, 360.0)
                self._pending_actions.append(("apply_limits", None))
            if filter_bandwidth_hz is not None:
                self.filter_bandwidth_hz = clamp(float(filter_bandwidth_hz), 1.0, 40.0)
                self._pending_actions.append(("apply_filter_bw", self.filter_bandwidth_hz))
            if current_limit_a is not None:
                self.current_limit_a = clamp(float(current_limit_a), 0.2, self._max_hw_current_a)
                self._pending_actions.append(("apply_limits", None))
            if direction is not None:
                new_dir = -1 if int(direction) < 0 else 1
                if new_dir != self.direction:
                    cur_deg = self.motor_rad_to_deg(self._telemetry.motor_rad)
                    self.direction = new_dir
                    if abs(cur_deg) < 1.0:
                        self.zero_motor_rad = self._telemetry.motor_rad
                        self._desired_deg = 0.0
                        self._ramped_deg = 0.0
                    else:
                        new_deg = clamp(-cur_deg % 360.0, 0.0, 360.0)
                        eff = self.direction * self.motor_polarity
                        self.zero_motor_rad = (
                            self._telemetry.motor_rad
                            - eff * (new_deg * math.pi / 180.0) * self.gear_ratio
                        )
                        self._desired_deg = new_deg
                        self._ramped_deg = new_deg
            if gear_ratio is not None and float(gear_ratio) > 0:
                self.gear_ratio = float(gear_ratio)
            self._telemetry.direction = self.direction
            self._telemetry.max_speed_deg_s = self.max_speed_deg_s
            self._telemetry.filter_bandwidth_hz = self.filter_bandwidth_hz
            self._telemetry.current_limit_a = self.current_limit_a
            self._telemetry.gear_ratio = self.gear_ratio
            self._telemetry.target_deg = self._desired_deg
        self.save_config()

    # --- Low-level Commander serial helpers ---

    def _write_raw(self, text: str) -> None:
        if not self._ser or not self._ser.is_open:
            raise serial.SerialException("Serial port not open")
        self._ser.write(text.encode("ascii"))

    def _read_line(self, deadline: float) -> Optional[str]:
        if not self._ser or not self._ser.is_open:
            raise serial.SerialException("Serial port not open")
        while True:
            idx = self._rx_buf.find(b"\n")
            if idx >= 0:
                raw = bytes(self._rx_buf[:idx])
                del self._rx_buf[: idx + 1]
                return raw.decode("ascii", errors="replace").strip()
            if time.monotonic() >= deadline:
                return None
            chunk = self._ser.readline()
            if chunk:
                self._rx_buf.extend(chunk)

    def _ask(self, cmd: str, timeout: float = 0.35) -> Optional[str]:
        self._write_raw(cmd + "\n")
        prefix = reply_prefix(cmd)
        target_cmd = len(prefix) == 1 and prefix.isalpha()
        deadline = time.monotonic() + timeout
        while True:
            line = self._read_line(deadline)
            if line is None:
                raise TimeoutError(f"Timeout waiting for reply to {cmd!r}")
            if line.startswith(prefix):
                payload = line[len(prefix) :]
                if payload.startswith(("MOT:", "CS:", "ERR-", "ESP32-", "SimpleFOC")):
                    continue
                if target_cmd and parse_number(payload) is None and payload.strip().lower() != "err":
                    continue
                if payload.strip().lower() == "err":
                    return None
                return payload.strip()

    def _handshake_commander(self) -> dict[str, str]:
        deadline = time.monotonic() + 3.0
        switched = False
        while time.monotonic() < deadline:
            self._write_raw("\n@3\n")
            sub_deadline = min(deadline, time.monotonic() + 0.45)
            while True:
                line = self._read_line(sub_deadline)
                if line is None:
                    break
                if line.startswith("@") and "machine" in line:
                    switched = True
                    break
            if switched:
                break
        if not switched:
            raise TimeoutError(
                f"No SimpleFOC Commander response at {self.baud_rate} baud"
            )
        time.sleep(0.03)
        self._rx_buf.clear()
        self._ser.reset_input_buffer()  # type: ignore[union-attr]

        self._write_raw("?\n")
        letters: dict[str, str] = {}
        scan_deadline = time.monotonic() + 0.4
        while True:
            line = self._read_line(scan_deadline)
            if line is None:
                break
            if line.startswith("?") and len(line) >= 3 and line[2] == ":":
                letters[line[1]] = line[3:].strip()
                scan_deadline = time.monotonic() + 0.1
        return letters

    def _read_fast_state(self) -> tuple[float, float, float, float]:
        """Returns `(iq, iq_set, vel_rad_s, angle_rad)`."""
        if self._has_bench:
            rep = self._ask("BF")
            vals = parse_numbers(rep or "")
            if not vals or len(vals) < 4:
                raise ValueError(f"Bad BF reply: {rep!r}")
            return vals[0], vals[1], vals[2], vals[3]
        rep = self._ask("MMG7")
        vals = parse_numbers(rep or "", separator="\t")
        if not vals or len(vals) < 7:
            iq = parse_number(self._ask("MMG3") or "") or 0.0
            vel = parse_number(self._ask("MMG5") or "") or 0.0
            ang = parse_number(self._ask("MMG6") or "") or 0.0
            return iq, 0.0, vel, ang
        return vals[3], vals[0], vals[5], vals[6]

    def _connect(self) -> bool:
        port = find_simplefoc_port(self.preferred_port or None)
        if not port:
            with self._lock:
                self._telemetry.connected = False
                self._telemetry.port = ""
                self._telemetry.state_name = "DISCONNECTED"
                self._telemetry.last_error_msg = "ESP32 SimpleFOC adapter not detected on USB"
            return False

        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = self.baud_rate
            ser.timeout = 0.05
            ser.write_timeout = 0.4
            ser.dtr = False
            ser.rts = False
            ser.exclusive = True
            ser.open()
            self._ser = ser
            self._rx_buf.clear()
            ser.reset_input_buffer()

            letters = self._handshake_commander()
            if "M" not in letters:
                raise RuntimeError(f"Sketch missing Commander 'M' command (found: {letters})")
            self._has_bench = "B" in letters
            self._ask("#5")

            board_name = "ESP32 SimpleFOC"
            fw_str = "Commander"
            pp = self.pole_pairs
            imax = 3.0
            vbus = 24.0
            drv_temp: Optional[float] = None
            m_status = 4
            faults_mask = 0
            enabled = False

            if self._has_bench:
                info = parse_bench_info(self._ask("BI") or "")
                board_name = info.get("board", board_name)
                fw_str = f"simplefoc_micro v{info.get('fw', '1.0')}"
                if "pp" in info and parse_number(info["pp"]):
                    pp = int(float(info["pp"]))
                if "imax" in info and parse_number(info["imax"]):
                    imax = float(info["imax"])
                bs = parse_numbers(self._ask("BS") or "")
                if bs and len(bs) >= 6:
                    vbus = bs[0]
                    drv_temp = None if math.isnan(bs[1]) else bs[1]
                    m_status = int(bs[3])
                    faults_mask = int(bs[4])
                    enabled = int(bs[5]) == 1
            else:
                enabled = (parse_number(self._ask("ME") or "") or 0.0) == 1.0

            iq, iq_sp, vel_rad, pos_rad = self._read_fast_state()

            ports_info = [p for p in serial.tools.list_ports.comports() if p.device == port]
            ser_num = ports_info[0].serial_number if ports_info and ports_info[0].serial_number else ""

            with self._lock:
                self.pole_pairs = pp
                self._max_hw_current_a = imax
                self.current_limit_a = min(self.current_limit_a, imax)

                if not self._zero_initialized:
                    if (
                        self._last_saved_motor_rad is not None
                        and self._last_saved_zero_rad is not None
                        and abs(pos_rad - self._last_saved_motor_rad) < 1.0
                    ):
                        self.zero_motor_rad = self._last_saved_zero_rad
                    else:
                        self.zero_motor_rad = pos_rad
                    self._zero_initialized = True

                cur_deg = clamp(self.motor_rad_to_deg(pos_rad), 0.0, 360.0)
                self._desired_deg = cur_deg
                self._ramped_deg = cur_deg
                self._desired_armed = enabled

                self._telemetry.connected = True
                self._telemetry.port = port
                self._telemetry.board = board_name
                self._telemetry.firmware = fw_str
                self._telemetry.serial_number = ser_num
                self._telemetry.vbus_voltage = vbus
                self._telemetry.driver_temp_c = drv_temp
                self._telemetry.iq_measured = iq
                self._telemetry.iq_setpoint = iq_sp
                self._telemetry.output_torque_nm = iq * self.torque_constant * self.gear_ratio
                self._telemetry.motor_rad = pos_rad
                self._telemetry.motor_turns = pos_rad / TWO_PI
                self._telemetry.motor_vel_rad_s = vel_rad
                self._telemetry.motor_vel_turns_s = vel_rad / TWO_PI
                self._telemetry.encoder_deg = self.motor_rad_to_deg(pos_rad)
                self._telemetry.output_vel_deg_s = (
                    (self.direction * self.motor_polarity) * vel_rad * (180.0 / math.pi) / self.gear_ratio
                )
                self._telemetry.target_deg = cur_deg
                self._telemetry.ramped_deg = cur_deg
                self._telemetry.zero_motor_rad = self.zero_motor_rad
                self._telemetry.motor_status = m_status
                self._telemetry.armed = enabled
                self._telemetry.state_name = (
                    "CLOSED_LOOP" if enabled else MOTOR_STATUS_NAMES.get(m_status, "IDLE")
                )
                self._telemetry.motor_calibrated = m_status == 4
                self._telemetry.encoder_ready = m_status == 4
                self._telemetry.pole_pairs = pp
                self._telemetry.max_current_a = imax
                self._telemetry.current_limit_a = self.current_limit_a
                self._telemetry.torque_constant = self.torque_constant
                self._telemetry.gear_ratio = self.gear_ratio
                self._telemetry.motor_kv = self.motor_kv
                self._telemetry.direction = self.direction
                self._telemetry.max_speed_deg_s = self.max_speed_deg_s
                self._telemetry.filter_bandwidth_hz = self.filter_bandwidth_hz
                self._telemetry.fault_mask = faults_mask
                self._telemetry.faults = decode_fault_bits(faults_mask)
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

    def _apply_motor_limits(self) -> None:
        motor_vel_rad_s = max(
            1.0, (self.max_speed_deg_s * 1.25 * math.pi / 180.0) * self.gear_ratio
        )
        self._ask(f"MLC{self.current_limit_a:.3f}")
        self._ask(f"MLV{motor_vel_rad_s:.3f}")
        if self._has_bench:
            self._ask(f"BO{motor_vel_rad_s * 1.35:.3f}")

    def _apply_filter_bw(self, bw_hz: float) -> None:
        # Convert bandwidth (Hz) to LPF Tf = 1 / (2*pi*f)
        tf = clamp(1.0 / (TWO_PI * max(bw_hz, 1.0)), 0.002, 0.15)
        self._ask(f"MVF{tf:.4f}")
        if self._has_bench:
            self._ask(f"BL{tf:.4f}")

    def _enter_closed_loop(self) -> None:
        if self._has_bench:
            rem = int(parse_number(self._ask("BC") or "0") or 0)
            if rem:
                with self._lock:
                    self._telemetry.fault_mask = rem
                    self._telemetry.faults = decode_fault_bits(rem)
                    self._telemetry.last_error_msg = f"Cannot arm with active faults: {self._telemetry.faults}"
                return

        _, _, _, pos_rad = self._read_fast_state()
        self._apply_motor_limits()
        self._apply_filter_bw(self.filter_bandwidth_hz)
        # Switch to angle (position) control and seed target BEFORE enabling -> zero snap
        self._ask("MC2")
        self._ask(f"M{pos_rad:.5f}")
        if self._has_bench:
            self._ask("BW2.5")
            self._ask("BK")
        enabled = (parse_number(self._ask("ME1") or "0") or 0.0) == 1.0

        with self._lock:
            cur_deg = clamp(self.motor_rad_to_deg(pos_rad), 0.0, 360.0)
            self._desired_deg = cur_deg
            self._ramped_deg = cur_deg
            self._desired_armed = enabled
            self._telemetry.target_deg = cur_deg
            self._telemetry.ramped_deg = cur_deg
            self._telemetry.armed = enabled
            self._telemetry.state_name = "CLOSED_LOOP" if enabled else "IDLE"
            if not enabled:
                self._telemetry.last_error_msg = "Failed to enable SimpleFOC motor (check alignment/faults)"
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
                try:
                    self._ask("ME0")
                    self._ask("M0")
                    if self._has_bench:
                        self._ask("BW0")
                    _, _, _, pos_rad = self._read_fast_state()
                except Exception:
                    pos_rad = self._telemetry.motor_rad
                with self._lock:
                    cur_deg = clamp(self.motor_rad_to_deg(pos_rad), 0.0, 360.0)
                    self._desired_armed = False
                    self._desired_deg = cur_deg
                    self._ramped_deg = cur_deg
                    self._telemetry.armed = False
                    self._telemetry.state_name = "IDLE"
                    self._telemetry.target_deg = cur_deg
                    self._telemetry.ramped_deg = cur_deg
                    self._telemetry.last_error_msg = "E-STOP triggered (motor disabled)"
            elif action == "idle":
                self._ask("ME0")
                if self._has_bench:
                    self._ask("BW0")
                with self._lock:
                    self._desired_armed = False
                    self._telemetry.armed = False
                    self._telemetry.state_name = "IDLE"
            elif action == "arm":
                self._enter_closed_loop()
            elif action == "clear_errors":
                if self._has_bench:
                    rem = int(parse_number(self._ask("BC") or "0") or 0)
                else:
                    rem = 0
                with self._lock:
                    self._telemetry.fault_mask = rem
                    self._telemetry.faults = decode_fault_bits(rem)
                    self._telemetry.last_error_msg = "" if rem == 0 else f"Remaining faults: {self._telemetry.faults}"
            elif action == "align_motor":
                if not self._has_bench:
                    with self._lock:
                        self._telemetry.last_error_msg = "Firmware has no 'BA' align command; reset ESP32 instead"
                    continue
                with self._lock:
                    self._desired_armed = False
                    self._telemetry.armed = False
                    self._telemetry.state_name = "CALIBRATING"
                ok = (parse_number(self._ask("BA", timeout=20.0) or "0") or 0.0) == 1.0
                with self._lock:
                    self._telemetry.motor_calibrated = ok
                    self._telemetry.encoder_ready = ok
                    self._telemetry.state_name = "READY" if ok else "STARTUP_FAILED"
                    self._telemetry.last_error_msg = "" if ok else "Sensor alignment failed (check wiring/power)"
            elif action == "apply_limits":
                self._apply_motor_limits()
            elif action == "apply_filter_bw":
                self._apply_filter_bw(float(payload))
            elif action == "zero_here":
                _, _, _, pos_rad = self._read_fast_state()
                with self._lock:
                    self.zero_motor_rad = pos_rad
                    self._desired_deg = 0.0
                    self._ramped_deg = 0.0
                    self._telemetry.zero_motor_rad = pos_rad
                    self._telemetry.encoder_deg = 0.0
                    self._telemetry.target_deg = 0.0
                    self._telemetry.ramped_deg = 0.0
                if self._desired_armed:
                    self._ask(f"M{pos_rad:.5f}")
                self.save_config()
            elif action == "sync_angle":
                phys_deg = float(payload)
                with self._lock:
                    if phys_deg > 345.0 and self._telemetry.encoder_deg < 45.0:
                        phys_deg -= 360.0
                _, _, _, pos_rad = self._read_fast_state()
                clamped_deg = clamp(phys_deg, 0.0, 360.0)
                with self._lock:
                    eff = self.direction * self.motor_polarity
                    self.zero_motor_rad = (
                        pos_rad - eff * (phys_deg * math.pi / 180.0) * self.gear_ratio
                    )
                    self._desired_deg = clamped_deg
                    self._ramped_deg = clamped_deg
                    self._telemetry.zero_motor_rad = self.zero_motor_rad
                    self._telemetry.encoder_deg = phys_deg
                    self._telemetry.target_deg = clamped_deg
                    self._telemetry.ramped_deg = clamped_deg
                if self._desired_armed:
                    self._ask(f"M{pos_rad:.5f}")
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

                iq, iq_sp, vel_rad, pos_rad = self._read_fast_state()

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

                    cmd_rad = self.deg_to_motor_rad(self._ramped_deg)
                    send_pos = self._desired_armed

                if send_pos:
                    self._ask(f"M{cmd_rad:.5f}")

                slow_poll_counter += 1
                if slow_poll_counter >= 5:
                    slow_poll_counter = 0
                    if self._has_bench:
                        bs = parse_numbers(self._ask("BS") or "")
                        if bs and len(bs) >= 6:
                            vbus = bs[0]
                            drv_temp = None if math.isnan(bs[1]) else bs[1]
                            m_status = int(bs[3])
                            faults_mask = int(bs[4])
                            enabled = int(bs[5]) == 1
                        else:
                            vbus, drv_temp, m_status, faults_mask, enabled = 0.0, None, 0, 0, False
                    else:
                        enabled = (parse_number(self._ask("ME") or "0") or 0.0) == 1.0
                        vbus, drv_temp, m_status, faults_mask = 24.0, None, 4, 0

                    with self._lock:
                        self._telemetry.vbus_voltage = vbus
                        self._telemetry.driver_temp_c = drv_temp
                        self._telemetry.motor_status = m_status
                        self._telemetry.fault_mask = faults_mask
                        self._telemetry.faults = decode_fault_bits(faults_mask)
                        self._telemetry.armed = enabled
                        self._telemetry.motor_calibrated = m_status == 4
                        self._telemetry.encoder_ready = m_status == 4
                        self._telemetry.state_name = (
                            "CLOSED_LOOP"
                            if enabled
                            else MOTOR_STATUS_NAMES.get(m_status, f"STATUS_{m_status}")
                        )
                        if self._desired_armed and not enabled:
                            self._desired_armed = False
                            self._sweep_active = False
                            self._telemetry.sweep_active = False
                            if faults_mask:
                                self._telemetry.last_error_msg = (
                                    f"Drive fault: {', '.join(self._telemetry.faults)}"
                                )

                with self._lock:
                    self._telemetry.iq_measured = iq
                    self._telemetry.iq_setpoint = iq_sp
                    self._telemetry.output_torque_nm = (
                        iq * self.torque_constant * self.gear_ratio
                    )
                    self._telemetry.motor_rad = pos_rad
                    self._telemetry.motor_turns = pos_rad / TWO_PI
                    self._telemetry.motor_vel_rad_s = vel_rad
                    self._telemetry.motor_vel_turns_s = vel_rad / TWO_PI
                    self._telemetry.encoder_deg = self.motor_rad_to_deg(pos_rad)
                    self._telemetry.output_vel_deg_s = (
                        (self.direction * self.motor_polarity) * vel_rad * (180.0 / math.pi) / self.gear_ratio
                    )
                    self._telemetry.ramped_deg = self._ramped_deg
                    self._telemetry.zero_motor_rad = self.zero_motor_rad
                    self._telemetry.updated_at = time.time()

                time.sleep(0.015)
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
