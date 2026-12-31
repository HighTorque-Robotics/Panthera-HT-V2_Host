"""Replay the SDK's asynchronous query/reply cycle without connecting to motors."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import app as backend


class ScriptFeedbackTest(unittest.TestCase):
    def test_script_sleep_keeps_sampling_arm_gripper_and_temperature(self):
        states = [SimpleNamespace(num=0, position=0., velocity=0., torque=0., temp_mos=30+i)
                  for i in range(7)]
        robot = Mock(has_gripper=True)
        robot.get_current_state.return_value = states[:6]
        robot.get_current_state_gripper.return_value = states[-1]
        packets = []
        clock = [0.]

        def request():
            self.assertTrue(backend.motor_tx_lock.locked())
            for state in states:
                state.num += 1
            states[1].position += 0.001
            states[-1].position = min(1.6, states[-1].num * 2 / 30)

        def tick(_):
            clock[0] += 1 / 30
            if clock[0] >= 2:
                backend.loop_running = False

        robot.send_get_motor_state_cmd.side_effect = request
        with patch.multiple(backend, robot=robot, demo_mode=False, script_mode=True,
                            connected_clients={'offline'}, control_mode='gravity_comp',
                            loop_running=True, current_positions=[], current_torques=[],
                            current_velocities=[], current_wrench=[0.] * 6, JOINT_CONFIG=[],
                            temperature_feedback=backend.MotorTemperatures(6)), \
                patch.object(backend.time, 'time', side_effect=lambda: clock[0]), \
                patch.object(backend.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(backend.time, 'sleep', side_effect=tick), \
                patch.object(backend, '_script_display_fk', return_value=None), \
                patch.object(backend.socketio, 'emit', side_effect=lambda _, data: packets.append(data)):
            backend.state_broadcast_loop()

        self.assertGreaterEqual(len(packets), 60)
        self.assertEqual(robot.send_get_motor_state_cmd.call_count, len(packets))
        for i, packet in enumerate(packets):
            self.assertTrue(packet['script_running'])
            self.assertAlmostEqual(packet['positions'][1], i * 0.001)
            self.assertAlmostEqual(packet['gripper_position'], min(1.6, i * 2 / 30))
            if i > 10:
                self.assertEqual(packet['temperatures'], list(range(30, 37)))
        robot.send.assert_not_called()
        robot.Joint_Pos_Vel.assert_not_called()

    def test_bad_gripper_sample_never_substitutes_target(self):
        robot = Mock()
        robot.get_current_state_gripper.return_value = SimpleNamespace(position=1.2, fault=1)
        with patch.multiple(backend, robot=robot, demo_mode=False, _gripper_target=0.0):
            self.assertIsNone(backend._read_gripper_telemetry()['position'])
