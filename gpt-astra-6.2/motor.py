"""Session-scoped ODrive v3.6 rotary position control over USB ASCII."""

import math
import re
import threading
import time

import serial
from serial.tools import list_ports


IDLE = 1
CLOSED_LOOP = 8
PORT_ID = (0x1209, 0x0D32)
BENCH_SERIAL = "386C34603235"
AXIS_MOTOR_DISARMED = 0x20
AXIS_WATCHDOG_EXPIRED = 0x800
MOTOR_CONTROL_DEADLINE_MISSED = 0x10


class DriveIOError(RuntimeError):
    pass


def _number(reply):
    # The Makerbase fork appends a literal 'd' to some decimal integer fields.
    if re.fullmatch(r"-?\d+d", reply):
        reply = reply[:-1]
    if reply.lower() in ("true", "false"):
        return int(reply.lower() == "true")
    try:
        value = float(reply)
    except ValueError:
        raise DriveIOError(f"Unexpected ODrive response {reply!r}.") from None
    if not math.isfinite(value):
        raise DriveIOError(f"Invalid ODrive reading {reply!r}.")
    return value


class MotorController:
    def __init__(self):
        self.lock = threading.RLock()
        self.usb = None
        self.port = None
        self.serial = BENCH_SERIAL
        self.axis = None
        self.ratio = 36.0
        self.origin = None
        self.target = None
        self.armed = False
        self.saved = {}
        self.axes = []
        self.version = None
        self.message = ""

    def _open(self):
        if self.usb:
            return
        device = next((p for p in list_ports.comports()
                       if (p.vid, p.pid) == PORT_ID
                       and (p.serial_number or "").upper() == self.serial), None)
        if not device:
            raise DriveIOError("Waiting for the bench ODrive USB connection.")
        self.port = device.device
        self.usb = serial.Serial(self.port, 115200, timeout=.35, write_timeout=.35)
        self.usb.reset_input_buffer()
        if (self._read("hw_version_major"), self._read("hw_version_minor")) != (3, 6):
            raise DriveIOError("The USB controller did not identify as ODrive 3.6.")
        self.version = ".".join(str(int(self._read("fw_version_" + k)))
                                for k in ("major", "minor", "revision"))
        # Reconnect to this same serial number to finish a previously interrupted release.
        if self.axis is not None:
            self._release()

    def _send(self, command):
        line = (command + "\n").encode("ascii")
        if self.usb.write(line) != len(line):
            raise DriveIOError("Incomplete ODrive USB write.")

    def _query(self, command):
        self._send(command)
        data = self.usb.read_until(b"\n", 128)
        if not data.endswith(b"\n"):
            raise DriveIOError(f"No complete response from {self.port} to {command}.")
        try:
            return data.decode("ascii").strip()
        except UnicodeDecodeError:
            raise DriveIOError("Invalid ODrive serial response.") from None

    def _read(self, path):
        return _number(self._query("r " + path))

    def _path(self, suffix):
        return f"axis{self.axis}.{suffix}"

    def _write(self, suffix, value):
        self._send(f"w {self._path(suffix)} {value:.9g}")

    def _verified(self, suffix, value):
        self._write(suffix, value)
        if not math.isclose(self._read(self._path(suffix)), value, rel_tol=2e-6, abs_tol=1e-6):
            raise DriveIOError(f"Drive did not confirm {suffix}.")

    def _await_state(self, expected):
        until = time.monotonic() + .5
        while self._read(self._path("current_state")) != expected:
            if time.monotonic() >= until:
                raise DriveIOError(f"Axis {self.axis} did not enter drive state {expected}.")
            time.sleep(.015)

    def _axis_status(self, axis, *, active=False):
        def read(suffix):
            return self._read(f"axis{axis}.{suffix}")

        state = int(read("current_state"))
        fault = int(read("error"))
        calibrated = self.axes[axis]["motor_calibrated"] if active else bool(read("motor.is_calibrated"))
        encoder = bool(read("encoder.is_ready"))
        pos = read("encoder.pos_estimate") if encoder else None
        expected = CLOSED_LOOP if active else IDLE
        motor_fault = None
        recoverable = False
        reason = ""
        if fault:
            motor_fault = int(read("motor.error"))
            if (fault, motor_fault) == (AXIS_MOTOR_DISARMED, MOTOR_CONTROL_DEADLINE_MISSED):
                reason = f"M{axis} released after the drive missed a motor control deadline."
            elif (fault, motor_fault) == (AXIS_WATCHDOG_EXPIRED, 0):
                reason = f"M{axis} released after the drive watchdog timed out."
            else:
                reason = f"M{axis} reports drive fault 0x{fault:X} (motor 0x{motor_fault:X})."
            if (fault, motor_fault) in (
                (AXIS_MOTOR_DISARMED, MOTOR_CONTROL_DEADLINE_MISSED),
                (AXIS_WATCHDOG_EXPIRED, 0),
            ):
                recoverable = (state == IDLE and calibrated and encoder
                               and not read("controller.error") and not read("encoder.error"))
        elif state != expected:
            reason = f"Axis {axis} is in drive state {state}."
        elif not calibrated or not encoder:
            reason = f"Axis {axis} needs a calibrated motor and a ready encoder."
        return dict(axis=axis, state=state, ready=not reason, error=fault, recoverable=recoverable,
                    motor_error=motor_fault,
                    motor_calibrated=calibrated, encoder_ready=encoder,
                    position_turns=pos, message=reason)

    def _snapshot(self):
        measured = None
        if self.armed and self.axes:
            pos = self.axes[self.axis]["position_turns"]
            if pos is not None:
                measured = (pos - self.origin) * 360 / self.ratio
        return dict(connected=self.usb is not None, port=self.port, serial=self.serial,
                    firmware=self.version, axes=self.axes, armed=self.armed,
                    axis=self.axis if self.armed else None, ratio=self.ratio,
                    degrees=measured, target=self.target, message=self.message)

    def _disconnect(self, issue):
        # Do not clear saved settings on communication loss. The hardware watchdog
        # independently idles the axis, and a verified reconnect restores settings.
        self.message = str(issue)
        self.armed = False
        self.target = None
        self.axes = []
        if self.usb is not None:
            self.usb.close()
            self.usb = None

    def _release(self):
        if self.axis is None:
            return
        self.armed = False
        self.target = None
        self._write("requested_state", IDLE)
        self._await_state(IDLE)
        # Restore original limits and modes only after confirming the motor is idle.
        for key in reversed(list(self.saved)):
            self._verified(key, self.saved[key])
            del self.saved[key]
        self.axis = self.origin = None

    def status(self, *, heartbeat=False):
        with self.lock:
            try:
                self._open()
                if self.armed:
                    own = self._axis_status(self.axis, active=True)
                    self.axes = [own if row["axis"] == self.axis else row for row in self.axes]
                    if not own["ready"]:
                        self.message = own["message"]
                        self._release()
                        self.axes = [self._axis_status(i) for i in (0, 1)]
                    elif heartbeat:
                        self._send(f"u {self.axis}")
                else:
                    self.axes = [self._axis_status(i) for i in (0, 1)]
                    if not self.message or self.axes[0]["ready"]:
                        self.message = ""
            except (OSError, DriveIOError) as exc:
                self._disconnect(exc)
            return self._snapshot()

    def reset_fault(self, axis=0):
        if type(axis) is not int or axis not in (0, 1):
            raise ValueError("Choose axis 0 or 1.")
        with self.lock:
            state = self.status()
            if not state["connected"]:
                raise RuntimeError(self.message)
            if self.armed or any(row["state"] != IDLE for row in self.axes):
                raise RuntimeError("Both motor axes must be idle to reset a drive fault.")
            row = self.axes[axis]
            if not row["recoverable"]:
                raise RuntimeError(row["message"] or f"M{axis} has no recoverable drive fault.")
            try:
                # The legacy error properties are writable individually. Avoid a device-wide
                # clear so faults on the other axis are preserved.
                keys = [f"axis{axis}.error"]
                if row["motor_error"]:
                    keys.insert(0, f"axis{axis}.motor.error")
                for key in keys:
                    self._send(f"w {key} 0")
                    if self._read(key):
                        raise DriveIOError(f"Drive did not clear {key}.")
            except (OSError, DriveIOError) as exc:
                self._disconnect(exc)
                raise RuntimeError(f"Drive fault reset could not be confirmed: {exc}") from exc
            self.message = ""
            return self.status()

    def _change(self, key, value, *, cap=False):
        old = self._read(self._path(key))
        if cap:
            if old <= 0:
                raise ValueError(f"The configured {key} must be positive.")
            value = min(old, value)
        if value != old:
            self.saved.setdefault(key, old)
            self._verified(key, value)

    def _fail_action(self, issue):
        try:
            if self.usb is not None:
                self._release()
        except (OSError, DriveIOError) as exc:
            self._disconnect(f"{issue} Release could not be confirmed: {exc}")
        self.message = str(issue) if self.usb is not None else self.message
        raise RuntimeError(self.message) from issue

    def arm(self, axis=0, ratio=36):
        if type(axis) is not int or axis not in (0, 1):
            raise ValueError("Choose axis 0 or 1.")
        if type(ratio) not in (int, float) or not math.isfinite(ratio) or not 1 <= ratio <= 1000:
            raise ValueError("Gear ratio must be between 1 and 1000.")
        with self.lock:
            state = self.status()
            if not state["connected"]:
                raise RuntimeError(self.message)
            if self.armed:
                raise RuntimeError("The motor is already enabled.")
            if not self.axes[axis]["ready"]:
                raise RuntimeError(self.axes[axis]["message"])
            self.axis, self.ratio = axis, ratio
            try:
                read = lambda key: self._read(self._path(key))
                for key in ("motor.error", "encoder.error", "controller.error"):
                    if read(key):
                        raise ValueError(f"The drive reports {key}.")
                if read("controller.config.circular_setpoints") or read("controller.config.load_encoder_axis") != axis:
                    raise ValueError("The drive must use its own linear encoder for position control.")
                if abs(read("encoder.vel_estimate")) > .1:
                    raise ValueError("Let the actuator come to rest before enabling control.")
                if read("config.enable_watchdog") and read("config.watchdog_timeout") < 1.5:
                    raise ValueError("The existing watchdog timeout is too short for browser control.")
                configured_speed = read("controller.config.vel_limit")
                if configured_speed <= 0:
                    raise ValueError("The configured controller velocity limit must be positive.")
                # A reduced current limit and a moderate trajectory suit the unloaded bench actuator.
                for key, limit in (("motor.config.current_lim", 5),
                                   ("trap_traj.config.vel_limit", min(4, ratio / 8, configured_speed)),
                                   ("trap_traj.config.accel_limit", min(5, ratio / 4)),
                                   ("trap_traj.config.decel_limit", min(5, ratio / 4))):
                    self._change(key, limit, cap=True)
                timeout = min(3, read("config.watchdog_timeout")) if read("config.enable_watchdog") else 3
                self._change("config.watchdog_timeout", timeout)
                self._send(f"u {axis}")
                self._change("config.enable_watchdog", 1)
                # The legacy firmware can snap to zero if entering closed loop directly
                # in trajectory mode. Seed passthrough at the measured pose first.
                self._change("controller.config.control_mode", 3)
                self._change("controller.config.input_mode", 1)
                self._change("controller.input_vel", 0)
                self._change("controller.input_torque", 0)
                self.origin = read("encoder.pos_estimate")
                self._verified("controller.input_pos", self.origin)
                self._write("requested_state", CLOSED_LOOP)
                self._await_state(CLOSED_LOOP)
                self._change("controller.config.input_mode", 5)
                self._send(f"t {axis} {self.origin:.9g}")
                self.target = 0.0
                self.armed = True
                self.message = ""
                result = self.status(heartbeat=True)
                if not result["armed"]:
                    raise DriveIOError(result["message"] or "Closed-loop control was lost.")
                return result
            except (OSError, DriveIOError, ValueError) as exc:
                self._fail_action(exc)

    def move(self, degrees):
        if type(degrees) not in (int, float) or not math.isfinite(degrees) or not 0 <= degrees <= 360:
            raise ValueError("Output position must be between 0 and 360 degrees.")
        with self.lock:
            if not self.armed:
                raise RuntimeError("Enable position control first.")
            try:
                if self._read(self._path("current_state")) != CLOSED_LOOP or self._read(self._path("error")):
                    raise DriveIOError("The axis lost closed-loop control.")
                destination = self.origin + degrees * self.ratio / 360
                self._send(f"t {self.axis} {destination:.9g}")
                if not math.isclose(self._read(self._path("controller.input_pos")), destination,
                                    rel_tol=2e-6, abs_tol=2e-6):
                    raise DriveIOError("Drive did not confirm the requested position.")
                self.target = degrees
                return self._snapshot()
            except (OSError, DriveIOError) as exc:
                self._fail_action(exc)

    def stop(self):
        with self.lock:
            try:
                if self.axis is not None:
                    self._open()
                    self._release()
            except (OSError, DriveIOError) as exc:
                self._disconnect(exc)
                raise RuntimeError(f"Motor release could not be confirmed: {exc}") from exc
            return self.status()

    def close(self):
        with self.lock:
            try:
                if self.axis is not None:
                    self._open()
                    self._release()
            finally:
                self._disconnect("Control panel closed.")
