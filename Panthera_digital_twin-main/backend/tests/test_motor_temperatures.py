"""Offline checks for optional motor-driver telemetry."""
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motor_temperatures import MotorTemperatures, enable_temperature_feedback, sdk_startup_log


class TemperatureTest(unittest.TestCase):
    def test_require_compatible_version_for_every_can_port(self):
        robot = Mock(can_ports=[1, 2])
        sdk = SimpleNamespace(QueryMode=SimpleNamespace(FAULT_TEMP_POS_VEL_TQE=42))
        first = b'\x1b[1;32m[CanPort1] comm board version: v6.1.0\x1b[0m\n'
        second = b'[CanPort2] comm board version: v6.1.1\n'
        with patch.dict(sys.modules, {'hightorque_robot': sdk}):
            for log in (b'', first, first * 2, first + second.replace(b'6.1.1', b'6.0.9')):
                self.assertFalse(enable_temperature_feedback(robot, log))
            robot.set_state_query.assert_not_called()
            with sdk_startup_log() as log:
                os.write(1, first + second)
            self.assertTrue(enable_temperature_feedback(robot, log))
            robot.set_state_query.assert_called_once_with(42)

    def test_restore_stdout_on_init_error(self):
        before = os.fstat(1)
        with self.assertRaises(RuntimeError):
            with sdk_startup_log():
                raise RuntimeError('missing hardware')
        self.assertEqual(os.fstat(1).st_ino, before.st_ino)

    def test_missing_tee_does_not_repeat_init(self):
        init = Mock()
        with patch('motor_temperatures.subprocess.Popen', side_effect=OSError):
            with sdk_startup_log() as log:
                init()
        init.assert_called_once()
        self.assertFalse(log)

    @patch('motor_temperatures.time.monotonic')
    def test_read_only_fresh_values_and_expire_individual_motors(self, clock):
        states = [SimpleNamespace(num=1, temp_mos=t) for t in (0, 31.5, 32, float('nan'), 999, 36, 27)]
        robot = Mock(has_gripper=True)
        robot.get_current_state.return_value = states[:6]
        robot.get_current_state_gripper.return_value = states[6]
        data = MotorTemperatures(6)
        clock.return_value = 0
        data.update(robot)
        clock.return_value = 0.3
        data.update(robot)
        self.assertEqual(data.values, [None] * 7)
        for state in states:
            state.num += 1
        clock.return_value = 0.6
        data.update(robot)
        self.assertEqual(data.values, [0, 31.5, 32, None, None, 36, 27])
        states[1].num += 1
        clock.return_value = 1.7
        robot.has_gripper = False
        data.update(robot)
        self.assertEqual(data.values, [None, 31.5, None, None, None, None, None])
        robot.send_get_motor_state_cmd.assert_not_called()

    @patch('motor_temperatures.time.monotonic')
    def test_transient_read_failure_does_not_refresh_or_clear_last_sample(self, clock):
        state = SimpleNamespace(num=1, temp_mos=32.)
        robot = Mock(has_gripper=False)
        robot.get_current_state.return_value = [state]
        data = MotorTemperatures(1)
        clock.return_value = 0
        data.update(robot)
        state.num += 1
        clock.return_value = 0.3
        data.update(robot)
        robot.get_current_state.side_effect = RuntimeError('missed reply')
        clock.return_value = 0.6
        data.update(robot)
        self.assertEqual(data.values, [32., None])
        clock.return_value = 1.4
        data.update(robot)
        self.assertEqual(data.values, [None, None])
