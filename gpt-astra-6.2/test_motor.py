"""Hardware-free checks for encoder units, arming order, and release recovery."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

from motor import BENCH_SERIAL, MotorController


class FakeDrive:
    def __init__(self):
        self.commands = []
        self.reply = b""
        self.fail_key = None
        self.values = {"hw_version_major": 3, "hw_version_minor": 6,
                       "fw_version_major": 0, "fw_version_minor": 0, "fw_version_revision": 0}
        for i in (0, 1):
            fields = {
                "error": "0d", "motor.error": "0d", "encoder.error": "0d", "controller.error": "0d",
                "current_state": 1, "motor.is_calibrated": 1-i, "encoder.is_ready": 1-i,
                "encoder.pos_estimate": 10.125, "encoder.vel_estimate": 0,
                "controller.config.circular_setpoints": 0, "controller.config.load_encoder_axis": i,
                "controller.config.vel_limit": 60, "motor.config.current_lim": 30,
                "trap_traj.config.vel_limit": 10, "trap_traj.config.accel_limit": 7,
                "trap_traj.config.decel_limit": 8, "config.watchdog_timeout": 0,
                "config.enable_watchdog": 0, "controller.config.control_mode": 2,
                "controller.config.input_mode": 2, "controller.input_vel": 1,
                "controller.input_torque": .2, "controller.input_pos": 100,
            }
            self.values.update({f"axis{i}.{k}": v for k, v in fields.items()})

    def reset_input_buffer(self):
        self.reply = b""

    def close(self):
        pass

    def write(self, data):
        command = data.decode().strip()
        self.commands.append(command)
        action, key, *fields = command.split()
        if action == "r":
            self.reply = f"{self.values[key]}\r\n".encode()
        elif action == "w":
            value = float(fields[0])
            if key == self.fail_key:
                self.fail_key = None
            else:
                self.values[key] = value
                if key.endswith(".requested_state"):
                    self.values[key.replace(".requested_state", ".current_state")] = value
        elif action == "t":
            self.values[f"axis{key}.controller.input_pos"] = float(fields[0])
        return len(data)

    def read_until(self, *args):
        reply, self.reply = self.reply, b""
        return reply


class MotorTest(unittest.TestCase):
    def setUp(self):
        self.dev = FakeDrive()
        port = SimpleNamespace(vid=0x1209, pid=0x0d32, serial_number=BENCH_SERIAL, device="COM6")
        self.enterContext(patch("motor.list_ports.comports", return_value=[port]))
        self.enterContext(patch("motor.serial.Serial", return_value=self.dev))
        self.motor = MotorController()

    def test_startup_is_read_only_and_unconfigured_axis_cannot_arm(self):
        status = self.motor.status()
        self.assertTrue(status["axes"][0]["ready"])
        self.assertFalse(status["axes"][1]["ready"])
        with self.assertRaises(RuntimeError):
            self.motor.arm(1)
        self.assertTrue(all(line.startswith("r ") for line in self.dev.commands))

    def test_full_output_turn_and_restoration(self):
        original = dict(self.dev.values)
        enabled = self.motor.arm()
        self.assertTrue(enabled["armed"])
        before_entry = self.dev.commands[:self.dev.commands.index("w axis0.requested_state 8")]
        self.assertIn("w axis0.controller.input_pos 10.125", before_entry)
        self.assertIn("w axis0.controller.config.input_mode 1", before_entry)
        self.assertNotIn("w axis0.controller.config.input_mode 5", before_entry)
        self.assertEqual(self.dev.values["axis0.motor.config.current_lim"], 5)
        self.assertEqual(self.dev.values["axis0.trap_traj.config.vel_limit"], 4)
        self.assertEqual(self.dev.values["axis0.trap_traj.config.accel_limit"], 5)
        self.assertEqual(self.dev.values["axis0.trap_traj.config.decel_limit"], 5)
        self.assertEqual(self.dev.values["axis0.config.enable_watchdog"], 1)
        self.dev.commands.clear()
        self.assertEqual(self.motor.move(360)["target"], 360)
        self.assertEqual(self.dev.values["axis0.controller.input_pos"], 46.125)
        self.assertEqual(self.dev.commands, [
            "r axis0.current_state", "r axis0.error", "t 0 46.125", "r axis0.controller.input_pos",
        ])
        self.dev.values["axis0.encoder.pos_estimate"] = 28.125
        self.dev.commands.clear()
        self.assertEqual(self.motor.status()["degrees"], 180)
        self.assertNotIn("u 0", self.dev.commands)
        self.assertFalse(any("axis1." in line for line in self.dev.commands))
        self.motor.status(heartbeat=True)
        self.assertIn("u 0", self.dev.commands)
        self.assertFalse(self.motor.stop()["armed"])
        for key in original:
            if key not in ("axis0.controller.input_pos", "axis0.encoder.pos_estimate"):
                self.assertEqual(self.dev.values[key], original[key], key)

    def test_failed_setup_rolls_back_and_does_not_enter_closed_loop(self):
        self.dev.fail_key = "axis0.trap_traj.config.accel_limit"
        with self.assertRaises(RuntimeError):
            self.motor.arm()
        self.assertNotIn("w axis0.requested_state 8", self.dev.commands)
        self.assertEqual(self.dev.values["axis0.motor.config.current_lim"], 30)
        self.assertEqual(self.dev.values["axis0.trap_traj.config.vel_limit"], 10)
        self.assertFalse(self.motor.status()["armed"])

    def test_watchdog_expiry_releases_settings_and_prevents_stale_command(self):
        self.motor.arm()
        self.dev.values["axis0.current_state"] = 1
        self.dev.values["axis0.error"] = "2048d"
        status = self.motor.status(heartbeat=True)
        self.assertFalse(status["armed"])
        self.assertEqual(status["axes"][0]["error"], 0x800)
        self.assertTrue(status["axes"][0]["recoverable"])
        self.assertEqual(self.dev.values["axis0.config.enable_watchdog"], 0)
        with self.assertRaises(RuntimeError):
            self.motor.move(1)

    def test_timing_fault_reset_clears_only_m0_and_keeps_it_idle(self):
        self.dev.values.update({"axis0.error": "32d", "axis0.motor.error": "16d", "axis1.error": "64d"})
        row = self.motor.status()["axes"][0]
        self.assertTrue(row["recoverable"])
        self.assertIn("missed a motor control deadline", row["message"])
        self.assertFalse(row["ready"])
        self.assertTrue(all(line.startswith("r ") for line in self.dev.commands))

        self.dev.commands.clear()
        state = self.motor.reset_fault(0)
        self.assertFalse(state["armed"])
        self.assertTrue(state["axes"][0]["ready"])
        self.assertEqual(state["axes"][0]["state"], 1)
        self.assertEqual(state["axes"][1]["error"], 64)
        self.assertEqual([line for line in self.dev.commands if line.startswith("w ")],
                         ["w axis0.motor.error 0", "w axis0.error 0"])

    def test_reset_rejects_active_axes_and_faults_outside_the_allowlist(self):
        self.dev.values.update({"axis0.error": "32d", "axis0.motor.error": "16d", "axis1.current_state": 8})
        with self.assertRaisesRegex(RuntimeError, "Both motor axes must be idle"):
            self.motor.reset_fault(0)
        self.dev.values.update({"axis0.error": "64d", "axis0.motor.error": "4096d", "axis1.current_state": 1})
        with self.assertRaisesRegex(RuntimeError, "fault 0x40"):
            self.motor.reset_fault(0)
        self.assertTrue(all(line.startswith("r ") for line in self.dev.commands))

    def test_invalid_targets_never_reach_drive(self):
        self.motor.arm()
        for invalid in (-1, 361, float("nan"), True):
            with self.assertRaises(ValueError):
                self.motor.move(invalid)


if __name__ == "__main__":
    unittest.main()
